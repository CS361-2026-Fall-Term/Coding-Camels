
from panda3d.core import Vec3, TextNode
import math


class Drone:

    # General parameters
    SCALE = 1.0
    ALTITUDE_SPEED = 50.0

    # Circle parameters
    RADIUS = 30.0
    ANGULAR_SPEED = 30.0   # deg/sec

    def __init__(self, parent, STARTING_POSITION, ):
        self.node = base.loader.load_model("assets/sphere.obj")
        self.node.reparent_to(parent)
        self.node.set_scale(self.SCALE)
        self.node.set_color(1.0, 0.0, 0.0, 1.0)

        self.center = Vec3(STARTING_POSITION[0], STARTING_POSITION[1], 0.0)
        self.altitude = STARTING_POSITION[2]
        self.node.set_pos(Vec3(self.center.x + self.RADIUS,
                               self.center.y,
                               self.altitude))

        self._keys = {"up": False, "down": False}
        self._angle = 0.0   # degrees along the circle

    def bind_keys(self, acceptor):
        acceptor.accept("arrow_up",      self._set_key, ["up", True])
        acceptor.accept("arrow_up-up",   self._set_key, ["up", False])
        acceptor.accept("arrow_down",    self._set_key, ["down", True])
        acceptor.accept("arrow_down-up", self._set_key, ["down", False])

    def _set_key(self, key, value):
        self._keys[key] = value

    def update(self, dt, DESTINATION_POSITION, SPEED):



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
            print("up pressed")
            new_z += self.ALTITUDE_SPEED * dt
        if self._keys["down"]:
            print("down pressed")
            new_z -= self.ALTITUDE_SPEED * dt


        # 5. Update internal position state and Panda3D Node position
        self.node.set_pos(Vec3(new_x, new_y, new_z))

    @property
    def position(self):
        return self.node.get_pos()

    @property
    def vertical_state(self):
        """One of: 'Ascending', 'Descending', 'Hovering'."""
        if self._keys["up"] and not self._keys["down"]:
            return "Status: Ascending"
        if self._keys["down"] and not self._keys["up"]:
            return "Status: Descending"
        return "Status: Maintaining Altitude"


class DroneLabel:
    """A text label that floats next to a node and faces the camera."""

    OFFSET = Vec3(0, 0, 15)   # how far above the drone to sit

    def __init__(self, parent, target):
        self.target = target                       # a NodePath
        self.node = TextNode("drone-label")
        self.node.setText("")
        self.node.setAlign(TextNode.ACenter)
        self.node.setTextColor(1, 1, 1, 1)

        self.np = parent.attach_new_node(self.node)
        self.np.setScale(8)                        # tune to taste
        self.np.setBillboardPointEye()             # always face the camera
        self.np.setLightOff()
        self.np.setBin("fixed", 100)               # draw on top of the sphere
        self.np.setDepthTest(False)

    def update(self):
        self.np.set_pos(self.target.get_pos() + self.OFFSET)
        p = self.target.get_pos()
        self.node.setText(f"({p.x:.1f}, {p.y:.1f}, {p.z:.1f})")