"""On-screen HUD: instructions, status, destination, queue, person-found banner."""
from direct.gui.OnscreenText import OnscreenText
from panda3d.core import TextNode, Vec3, Point3


class HUD:
    """All operator-facing on-screen text.

    Reads `drone.position` and `drone.vertical_state` each tick (polling).
    Receives `detections` from `main.update` (so it doesn't depend on lidar).
    Formats waypoints via the injected `get_terrain_z` callback.

    Not event-driven yet — that's the mission layer. For now it polls and
    receives arguments, matching the rest of the pre-mission architecture.
    """

    def __init__(self, base, drone, get_terrain_z, terrain_clearance):
        self.base = base
        self.drone = drone
        self.get_terrain_z = get_terrain_z
        self.terrain_clearance = terrain_clearance

        self.inst1 = OnscreenText(
            text="[Space]: Raise Altitude", style=1, fg=(1, 1, 1, 1), scale=.05,
            shadow=(0, 0, 0, 1), parent=base.a2dTopLeft,
            pos=(0.08, -0.06 - 0.04), align=TextNode.ALeft,
        )
        self.inst2 = OnscreenText(
            text="[Control]: Lower Altitude", style=1, fg=(1, 1, 1, 1), scale=.05,
            shadow=(0, 0, 0, 1), parent=base.a2dTopLeft,
            pos=(0.08, -0.12 - 0.04), align=TextNode.ALeft,
        )
        self.inst3 = OnscreenText(
            text="[Mouse]: Panning and Zooming", style=1, fg=(1, 1, 1, 1), scale=.05,
            shadow=(0, 0, 0, 1), parent=base.a2dTopLeft,
            pos=(0.08, -0.18 - 0.04), align=TextNode.ALeft,
        )
        self.status_label = OnscreenText(
            text="", style=1, fg=(1, 1, 1, 1), scale=.05,
            shadow=(0, 0, 0, 1), parent=base.a2dTopLeft,
            pos=(0.08, -0.28), align=TextNode.ALeft,
        )
        self.destination_label = OnscreenText(
            text="Destination: --", style=1, fg=(1, 1, 1, 1), scale=.05,
            shadow=(0, 0, 0, 1), parent=base.a2dTopLeft,
            pos=(0.08, -0.44 - 0.04), align=TextNode.ALeft,
        )
        self.queue_label = OnscreenText(
            text="Queue: []", style=1, fg=(1, 1, 1, 1), scale=.05,
            shadow=(0, 0, 0, 1), parent=base.a2dTopLeft,
            pos=(0.08, -0.50 - 0.04), align=TextNode.ALeft,
        )
        self.inst5 = OnscreenText(
            text=f"Waypoints: +{terrain_clearance:.0f} AGL",
            style=1, fg=(1, 1, 1, 1), scale=.05,
            shadow=(0, 0, 0, 1), parent=base.a2dTopLeft,
            pos=(0.08, -0.56 - 0.04), align=TextNode.ALeft,
        )
        self.person_found_label = OnscreenText(
            text="", style=1, fg=(0.2, 1, 0.2, 1), scale=0.12,
            shadow=(0, 0, 0, 1), parent=base.aspect2d,
            pos=(0, 0), align=TextNode.ACenter,
        )

        self.drone_label = DroneLabel(base.render, drone.node)
        self._persons_seen = set()

    # ------------------------------------------------------------------
    # UPDATE (called from main.update each frame)
    # ------------------------------------------------------------------

    def tick(self, dt, detections):
        """Refresh continuous labels and react to new person detections."""
        self.drone_label.update(self._format_waypoint(self.drone.position))
        self.status_label.setText(self.drone.vertical_state)

        for det in detections:
            if det.object_type != "person":
                continue
            key = id(det.object)
            if key in self._persons_seen:
                continue
            self._persons_seen.add(key)
            print("LIDAR: Missing person detected.")
            print(f"  Position: {det.position}")
            self.person_found_label.setText("PERSON FOUND!")

    # ------------------------------------------------------------------
    # SETTERS (called from main when queue changes)
    # ------------------------------------------------------------------

    def set_destination(self, wp):
        if wp is None:
            self.destination_label.setText("Destination: (queue empty)")
        else:
            self.destination_label.setText(
                f"Destination: {self._format_waypoint(wp)}"
            )

    def set_queue(self, waypoints):
        formatted = [self._format_waypoint(p) for p in waypoints]
        self.queue_label.setText("Queue: [" + ", ".join(formatted) + "]")

    # ------------------------------------------------------------------
    # FORMATTING
    # ------------------------------------------------------------------

    def _format_waypoint(self, wp):
        """Show (x, y) plus clearance above terrain instead of world z."""
        clearance = wp.z - self.get_terrain_z(wp.x, wp.y)
        return f"({wp.x:.1f}, {wp.y:.1f}, +{clearance:.1f})"


class DroneLabel:
    """Floating position label that follows a node and faces the camera."""

    OFFSET = Vec3(0, 0, 2)

    def __init__(self, parent, target):
        self.target = target
        self._last_text = None
        self.node = TextNode("drone-label")
        self.node.setText("")
        self.node.setAlign(TextNode.ACenter)
        self.node.setTextColor(1, 1, 1, 1)
        self.np = parent.attach_new_node(self.node)
        self.np.setScale(0.75)
        self.np.setBillboardPointEye()
        self.np.setLightOff()
        self.np.setBin("fixed", 100)
        self.np.setDepthTest(False)

    def update(self, text):
        p = self.target.get_pos()
        self.np.set_pos(p + self.OFFSET)
        if text != self._last_text:
            self.node.setText(text)
            self._last_text = text
