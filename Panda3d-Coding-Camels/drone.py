from panda3d.core import Vec3, TextNode
from panda3d.core import LineSegs, NodePath 
import math


class Drone:

    # General parameters
    SCALE = 1.0
    ALTITUDE_SPEED = 50.0
    MOVE_SPEED = 35.0
    YAW_SPEED = 90.0

    # Circle parameters
    RADIUS = 30.0
    ANGULAR_SPEED = 30.0   # deg/sec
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
        self.node.set_pos(Vec3(self.center.x + self.RADIUS,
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

    def update(self, dt, DESTINATION_POSITION=None, SPEED=30.0):
        current_pos = self.position
        current_hpr = self.node.get_hpr()

        # Handle Yaw (Q/E)
        heading_change = 0.0
        if self._keys["yaw_left"]:
            heading_change += self.YAW_SPEED * dt
        if self._keys["yaw_right"]:
            heading_change -= self.YAW_SPEED * dt

        new_h = current_hpr.x + heading_change
        self.node.set_h(new_h)

        #check if user is pressing any control keys
        is_user_controlling = any(self._keys.values())

        if is_user_controlling:

            # Calculate direction relative to heading (WASD)
            rad_h = math.radians(new_h)
            forward_x = -math.sin(rad_h)
            forward_y = math.cos(rad_h)
            right_x = math.cos(rad_h)
            right_y = math.sin(rad_h)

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

            # Throttle / Altitude (Space/Control)
            if self._keys["up"]:
                dz += self.ALTITUDE_SPEED * dt
            if self._keys["down"]:
                dz -= self.ALTITUDE_SPEED * dt

            # Apply manual position change
            self.node.set_pos(Vec3(current_pos.x + dx, current_pos.y + dy, current_pos.z + dz))

        else:
            # Polar to Cartesian coords
            dx = DESTINATION_POSITION[0] - self.position[0]
            dy = DESTINATION_POSITION[1] - self.position[1]
            dz = DESTINATION_POSITION[2] - self.position[2]

            # 2. Calculate horizontal distance
            distance = math.sqrt(dx * dx + dy * dy + dz * dz)
            step = SPEED * dt

            # 3. Update horizontal position toward destination
            if distance > step and distance != 0:
                new_x = self.position[0] + (dx / distance) * step
                new_y = self.position[1] + (dy / distance) * step
                new_z = self.position[2] + (dz / distance) * step
            else:
                new_x = DESTINATION_POSITION[0]
                new_y = DESTINATION_POSITION[1]
                new_z = DESTINATION_POSITION[2]

            # 4. Handle vertical movement directly on self.altitude
            if self._keys["up"]:
                new_z += self.ALTITUDE_SPEED * dt
            if self._keys["down"]:
                new_z -= self.ALTITUDE_SPEED * dt


            # 5. Update internal position state and Panda3D Node position
            self.node.set_pos(Vec3(new_x, new_y, new_z))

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
