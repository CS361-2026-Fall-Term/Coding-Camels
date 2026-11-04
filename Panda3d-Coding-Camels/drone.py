from panda3d.core import Vec3, TextNode, Point3
from panda3d.core import LineSegs, NodePath 
import math


class Drone:

    # General parameters
    SCALE = 1.0
    ALTITUDE_SPEED = 12.0
    MOVE_SPEED = 12.0
    YAW_SPEED = 90.0

    HEADING_BAR_LENGTH = 8.0
    HEADING_BAR_RADIUS = 0.15  # how far forward of the model's origin the bar starts

    def __init__(self, parent, STARTING_POSITION, ):
        self.node = base.loader.load_model("assets/sphere.obj")
        self.node.reparent_to(parent)
        self.node.set_scale(self.SCALE)
        self.node.set_color(1.0, 0.0, 0.0, 1.0)
        # Physical bounds exclude the decorative heading arrow.
        self.collision_bounds = self.node.getTightBounds(self.node)

        self.center = Vec3(STARTING_POSITION[0], STARTING_POSITION[1], 0.0)
        self.altitude = STARTING_POSITION[2]
        self.node.set_pos(Vec3(self.center.x,
                               self.center.y,
                               self.altitude))
        self._build_heading_bar()

        # Key state tracking map
        self._keys = {
            "forward": False,
            "backward": False,
            "left": False,
            "right": False,
            "up": False,
            "down": False,
            "yaw_left": False,
            "yaw_right": False
            }

        self._angle = 0.0   # degrees along the circle

        # Waypoint queue: FIFO list of Point3 targets.
        self.waypoints: list[Point3] = []
        # Distance (world units) at which a waypoint is considered reached.
        self.WAYPOINT_THRESHOLD = 0.5

    def get_speed(self):
        return self.MOVE_SPEED
    
    def _build_heading_bar(self):
        """
        A bar attached to the drone that always points along the drone's
        local +Y (nose) direction. Because it's parented to self.node,
        yaw/position updates are inherited automatically.
        """
        lines = LineSegs()
        lines.setColor(1.0, 1.0, 0.0, 1.0)   # yellow
        lines.setThickness(4)

        start = Vec3(0, self.HEADING_BAR_RADIUS, 0)
        end   = Vec3(0, self.HEADING_BAR_LENGTH, 0)

        # Main shaft
        lines.moveTo(start)
        lines.drawTo(end)

        # Optional arrowhead in the XY plane (nose direction = +Y)
        head = 1.0
        wing = 0.6
        lines.moveTo(end)
        lines.drawTo(end + Vec3( wing, -head, 0))
        lines.moveTo(end)
        lines.drawTo(end + Vec3(-wing, -head, 0))

        self.heading_bar = self.node.attachNewNode(lines.create())
        self.heading_bar.setLightOff()
        self.heading_bar.setBin("fixed", 90)      # draw above the model
        self.heading_bar.setDepthTest(False)

    def bind_keys(self, acceptor):
        # Movement controls (WASD)
        acceptor.accept("w",      self._set_key, ["forward", True])
        acceptor.accept("w-up",   self._set_key, ["forward", False])
        acceptor.accept("s",      self._set_key, ["backward", True])
        acceptor.accept("s-up",   self._set_key, ["backward", False])
        acceptor.accept("a",      self._set_key, ["left", True])
        acceptor.accept("a-up",   self._set_key, ["left", False])
        acceptor.accept("d",      self._set_key, ["right", True])
        acceptor.accept("d-up",   self._set_key, ["right", False])

        # Altitude / Throttle controls (Spacebar & Left Control)
        acceptor.accept("space",       self._set_key, ["up", True])
        acceptor.accept("space-up",    self._set_key, ["up", False])
        acceptor.accept("control",     self._set_key, ["down", True])
        acceptor.accept("control-up",  self._set_key, ["down", False])

        # Rotation / Yaw controls (Q & E)
        acceptor.accept("q",      self._set_key, ["yaw_left", True])
        acceptor.accept("q-up",   self._set_key, ["yaw_left", False])
        acceptor.accept("e",      self._set_key, ["yaw_right", True])
        acceptor.accept("e-up",   self._set_key, ["yaw_right", False])

    def _set_key(self, key, value):
        if key in self._keys:
            self._keys[key] = value
    
    def face_point(self, target, dt):
        """
        Rotate the drone toward a world-space target at YAW_SPEED.

        - Only yaw is affected; pitch/roll are untouched.
        - The math is the inverse of the forward vector used in update():
              forward_x = -sin(h)
              forward_y =  cos(h)
          so the desired yaw for a world-space direction (dx, dy) is
              h = atan2(-dx, dy)     (in radians)

        Returns True when the drone is already aligned (within one
        frame's yaw step) so callers can optionally stop steering.
        """
        pos = self.position
        dx = target.x - pos.x
        dy = target.y - pos.y

        # Vertical-only offset: don't spin in place.
        if abs(dx) < 1e-4 and abs(dy) < 1e-4:
            return True

        desired_h = math.degrees(math.atan2(-dx, dy))
        current_h = self.node.get_h()

        # Shortest signed angular difference in (-180, 180]
        diff = (desired_h - current_h + 180.0) % 360.0 - 180.0
        max_step = self.YAW_SPEED * dt

        if abs(diff) <= max_step:
            self.node.set_h(desired_h)
            return True

        self.node.set_h(current_h + math.copysign(max_step, diff))
        return False

    def has_translation_input(self):
        """Return whether the user is requesting position movement."""
        movement_keys = (
            "forward", "backward", "left", "right", "up", "down"
        )
        for key in movement_keys:
            if self._keys[key]:
                return True
        return False

    def get_forward_direction(self):
        """Return the drone's horizontal forward direction from its yaw."""
        heading = math.radians(self.node.get_h())
        return Vec3(-math.sin(heading), math.cos(heading), 0)

    def update_heading(self, dt, destination=None):
        """
        Update yaw without changing the drone's position.

        Manual Q/E rotation takes priority. During autonomous flight, the
        drone rotates toward its target and returns False until aligned.
        """
        manual_yaw = self._keys["yaw_left"] or self._keys["yaw_right"]
        any_key = any(self._keys.values())     # WASD, Q/E, space/control

        if manual_yaw:
            # Q/E explicitly rotate the drone
            heading_change = 0.0
            if self._keys["yaw_left"]:
                heading_change += self.YAW_SPEED * dt
            if self._keys["yaw_right"]:
                heading_change -= self.YAW_SPEED * dt
            self.node.set_h(self.node.get_h() + heading_change)
            return True

        if any_key:
            # Manual movement does not automatically change the drone's yaw.
            return True

        if destination is not None or self.current_waypoint is not None:
            target = self.current_waypoint
            if target is None:
                return Vec3(0, 0, 0)
            return self.face_point(target, dt)

        return True



    # Waypoint methods
    def enqueue_waypoint(self, position):
        """Add a world-space Point3 to the end of the queue."""
        if isinstance(position, Point3):
            point = Point3(position)
        else:
            point = Point3(position[0], position[1], position[2])
        self.waypoints.append(point)

    def clear_waypoints(self):
        self.waypoints.clear()

    @property
    def current_waypoint(self):
        """The next waypoint to fly toward, or None if the queue is empty."""
        return self.waypoints[0] if self.waypoints else None

    def waypoint_reached(self, threshold=None):
        """True if the drone is within threshold of the current waypoint."""
        if not self.waypoints:
            return False
        if threshold is None:
            threshold = self.WAYPOINT_THRESHOLD
        target = self.waypoints[0]
        return (self.position - target).length() < threshold

    def advance_waypoint(self):
        """Drop the front waypoint. Returns the new current waypoint or None."""
        if self.waypoints:
            self.waypoints.pop(0)
        return self.current_waypoint

    def has_waypoints(self):
        return bool(self.waypoints)



    def get_movement_delta(self, dt, DESTINATION_POSITION=None, SPEED=None):
        """Calculate intended movement without applying it to the drone."""
        if SPEED is None:
            SPEED = self.MOVE_SPEED

        current_pos = self.position
        forward = self.get_forward_direction()
        right = Vec3(forward.y, -forward.x, 0)

        if any(self._keys.values()):
            dx, dy, dz = 0.0, 0.0, 0.0
            if self._keys["forward"]:
                dx += forward.x * self.MOVE_SPEED * dt
                dy += forward.y * self.MOVE_SPEED * dt
            if self._keys["backward"]:
                dx -= forward.x * self.MOVE_SPEED * dt
                dy -= forward.y * self.MOVE_SPEED * dt
            if self._keys["left"]:
                dx -= right.x * self.MOVE_SPEED * dt
                dy -= right.y * self.MOVE_SPEED * dt
            if self._keys["right"]:
                dx += right.x * self.MOVE_SPEED * dt
                dy += right.y * self.MOVE_SPEED * dt

            if self._keys["up"]:
                dz += self.ALTITUDE_SPEED * dt
            if self._keys["down"]:
                dz -= self.ALTITUDE_SPEED * dt
            return Vec3(dx, dy, dz)

        target = self.current_waypoint
        # If no target, drone idles
        if target is None:
            return Vec3(0, 0, 0)


        dx = target.x - current_pos.x
        dy = target.y - current_pos.y
        dz = target.z - current_pos.z
        horizontal_distance = math.hypot(dx, dy)

        # Movement is along the drone's forward direction. update_heading()
        # must report alignment before this autonomous movement is applied.
        horizontal_step = min(SPEED * dt, horizontal_distance)
        step_x = forward.x * horizontal_step
        step_y = forward.y * horizontal_step

        # Vertical movement is handled independently of yaw.
        vertical_step = dz
        if abs(vertical_step) > SPEED * dt:
            vertical_step = math.copysign(SPEED * dt, vertical_step)

        return Vec3(step_x, step_y, vertical_step)

    def apply_movement(self, movement):
        """Apply a previously calculated movement delta to the drone."""
        current_pos = self.position
        self.node.set_pos(current_pos + Vec3(movement))

    def update(self, dt, DESTINATION_POSITION=None, SPEED=MOVE_SPEED):
        """Update heading, then move only after autonomous alignment."""
        is_aligned = self.update_heading(dt, DESTINATION_POSITION)
        if not is_aligned:
            return Vec3(0, 0, 0)

        movement = self.get_movement_delta(dt, DESTINATION_POSITION, SPEED)
        self.apply_movement(movement)
        return movement

    @property
    def position(self):
        return self.node.get_pos()

    @property
    def vertical_state(self):
        """One of: 'Ascending', 'Descending', 'Maintaining Altitude'."""
        if self._keys["up"] and not self._keys["down"]:
            return "Status: Ascending"
        if self._keys["down"] and not self._keys["up"]:
            return "Status: Descending"
        return "Status: Maintaining Altitude"


class DroneLabel:
    """A text label that floats next to a node and faces the camera."""

    OFFSET = Vec3(0, 0, 2)   # how far above the drone to sit

    def __init__(self, parent, target):
        self.target = target                       # a NodePath
        self.node = TextNode("drone-label")
        self.node.setText("")
        self.node.setAlign(TextNode.ACenter)
        self.node.setTextColor(1, 1, 1, 1)

        self.np = parent.attach_new_node(self.node)
        self.np.setScale(1)                        # size of label
        self.np.setBillboardPointEye()             # always face the camera
        self.np.setLightOff()
        self.np.setBin("fixed", 100)               # draw on top of the sphere
        self.np.setDepthTest(False)

    def update(self):
        self.np.set_pos(self.target.get_pos() + self.OFFSET)
        p = self.target.get_pos()
        self.node.setText(f"({p.x:.1f}, {p.y:.1f}, {p.z:.1f})")
