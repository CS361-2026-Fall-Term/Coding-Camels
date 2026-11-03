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

    def update(self, dt, DESTINATION_POSITION=None, SPEED=MOVE_SPEED):
        current_pos = self.position
        current_hpr = self.node.get_hpr()

        # ---- Yaw control ------------------------------------------------
        manual_yaw = self._keys["yaw_left"] or self._keys["yaw_right"]
        any_key = any(self._keys.values())     # WASD, Q/E, space/control

        if manual_yaw:
            # Q/E explicitly rotate the drone
            heading_change = 0.0
            if self._keys["yaw_left"]:
                heading_change += self.YAW_SPEED * dt
            if self._keys["yaw_right"]:
                heading_change -= self.YAW_SPEED * dt
            self.node.set_h(current_hpr.x + heading_change)

        elif any_key:
            # User is driving: do NOT auto-face. Keep current heading.
            pass

        elif DESTINATION_POSITION is not None:
            # Rotate toward the destination before moving.
            is_facing_target = self.face_point(
                Point3(*DESTINATION_POSITION),
                dt
            )

            # Wait until the drone is fully facing the destination.
            if not is_facing_target:
                return

        # Read the heading AFTER any of the above changed it.
        new_h = self.node.get_h()

        rad_h = math.radians(new_h)
        forward_x = -math.sin(rad_h)
        forward_y =  math.cos(rad_h)
        right_x   =  math.cos(rad_h)
        right_y   =  math.sin(rad_h)

        is_user_controlling = any(self._keys.values())

        if is_user_controlling:
            dx, dy, dz = 0.0, 0.0, 0.0
            if self._keys["forward"]:
                dx += forward_x * self.MOVE_SPEED * dt
                dy += forward_y * self.MOVE_SPEED * dt
            if self._keys["backward"]:
                dx -= forward_x * self.MOVE_SPEED * dt
                dy -= forward_y * self.MOVE_SPEED * dt
            if self._keys["left"]:
                dx -= right_x * self.MOVE_SPEED * dt
                dy -= right_y * self.MOVE_SPEED * dt
            if self._keys["right"]:
                dx += right_x * self.MOVE_SPEED * dt
                dy += right_y * self.MOVE_SPEED * dt

            if self._keys["up"]:
                dz += self.ALTITUDE_SPEED * dt
            if self._keys["down"]:
                dz -= self.ALTITUDE_SPEED * dt

            self.node.set_pos(Vec3(current_pos.x + dx,
                                   current_pos.y + dy,
                                   current_pos.z + dz))

        else:
            # Destination branch
            if DESTINATION_POSITION is None:
                return

            dx = DESTINATION_POSITION[0] - current_pos.x
            dy = DESTINATION_POSITION[1] - current_pos.y
            dz = DESTINATION_POSITION[2] - current_pos.z

            horizontal_distance = math.sqrt(dx * dx + dy * dy)
            if horizontal_distance > 1e-4:
                to_target_x = dx / horizontal_distance
                to_target_y = dy / horizontal_distance
            else:
                to_target_x = 0.0
                to_target_y = 0.0

            # Signed alignment: -1 (facing away) to +1 (facing target)
            forward_dot = to_target_x * forward_x + to_target_y * forward_y

            # No clamp: fly forward at full speed while the yaw catches up.
            # If the destination is behind, forward_dot is negative and the drone
            # briefly flies backward, then curves forward as it turns — matching
            # how a real quadcopter would behave.
            forward_speed = forward_dot * self.MOVE_SPEED

            step_x = forward_x * forward_speed * dt
            step_y = forward_y * forward_speed * dt

            # Don't overshoot horizontally
            if horizontal_distance < math.hypot(step_x, step_y):
                step_x = dx
                step_y = dy

            # Vertical: direct approach
            vertical_step = dz
            if abs(dz) > self.MOVE_SPEED * dt:
                vertical_step = math.copysign(self.MOVE_SPEED * dt, dz)

            self.node.set_pos(Vec3(current_pos.x + step_x,
                                   current_pos.y + step_y,
                                   current_pos.z + vertical_step))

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
        self.np.setScale(2)                        # tune to taste
        self.np.setBillboardPointEye()             # always face the camera
        self.np.setLightOff()
        self.np.setBin("fixed", 100)               # draw on top of the sphere
        self.np.setDepthTest(False)

    def update(self):
        self.np.set_pos(self.target.get_pos() + self.OFFSET)
        p = self.target.get_pos()
        self.node.setText(f"({p.x:.1f}, {p.y:.1f}, {p.z:.1f})")
