"""HUD: instructions panel, event log, and drone state label.

Two DirectFrames (mirroring the demo):
    instructions  — top-left, static key reference + live status lines
    log           — bottom-left, scrolling event feed (max LOG_MAX_LINES)

Plus:
    person_found_label  — centered banner, appears on first person detection
    drone_label         — floating label above the drone, shows AUTO/MANUAL/PAUSED
                          plus position. Hidden unless debug visuals are on.
"""
from collections import deque

from direct.gui.DirectGui import DirectFrame
from direct.gui.OnscreenText import OnscreenText
from panda3d.core import TextNode, Vec3


class HUD:
    LOG_MAX_LINES = 16
    DRONE_LABEL_OFFSET = Vec3(0, 0, 2)

    def __init__(self, base, drone, get_terrain_z, terrain_clearance, drone_bottom_offset=0.0):
        self.base = base
        self.drone = drone
        self.get_terrain_z = get_terrain_z
        self.terrain_clearance = terrain_clearance
        self.drone_bottom_offset = drone_bottom_offset

        self._persons_seen = set()
        self._log_lines = deque(maxlen=self.LOG_MAX_LINES)
        self._debug_enabled = False
        self._navigation_paused = False

        self._build_instructions_panel()
        self._build_log_panel()
        self._build_person_found_label()
        self._build_drone_label()

    # ------------------------------------------------------------------
    # CONSTRUCTION
    # ------------------------------------------------------------------

    def _build_instructions_panel(self):
        self._instructions_frame = DirectFrame(
            frameColor=(0, 0, 0, 0.65),
            frameSize=(0, 0.70, -1.20, 0),
            pos=(0.02, 0, -0.02),
            parent=self.base.a2dTopLeft,
        )

        instructions_text = (
            "W / S      Forward / Backward\n"
            "A / D      Strafe Left / Right\n"
            "Space      Ascend\n"
            "Ctrl       Descend\n"
            "Q / E      Rotate Drone\n"
            "Arrows     Sensor Aim\n"
            "- / =      Sensor Zoom\n"
            "(Scroll)   Sensor Zoom\n"
            "V          Toggle Camera View\n"
            "X          Toggle Camera Follow\n"
            "T          Pause Auto Navigation\n"
            "C          Toggle Debug\n"
            "Escape     Quit"
        )
        OnscreenText(
            text=instructions_text,
            parent=self._instructions_frame,
            pos=(0.03, -0.05),
            scale=0.04,
            fg=(1, 1, 1, 1),
            shadow=(0, 0, 0, 0.8),
            shadowOffset=(0.0015, 0.0015),
            align=TextNode.ALeft,
            mayChange=False,
        )
        self._battery_label = OnscreenText(
            text="Battery Remaining: 100%",
            parent=self._instructions_frame,
            pos=(0.03, -0.66),
            scale=0.04,
            fg=(0.5, 1.0, 0.5, 1.0),        # green by default
            shadow=(0, 0, 0, 0.8),
            shadowOffset=(0.0015, 0.0015),
            align=TextNode.ALeft,
            mayChange=True,
        )
        self._search_progress_label = OnscreenText(
            text="Search Progress: 0/100",
            parent=self._instructions_frame,
            pos=(0.03, -0.7),
            scale=0.04,
            fg=(1, 1, 1, 1),        # green by default
            shadow=(0, 0, 0, 0.8),
            shadowOffset=(0.0015, 0.0015),
            align=TextNode.ALeft,
            mayChange=True,
        )
        self._status_label = OnscreenText(
            text="",
            parent=self._instructions_frame,
            pos=(0.03, -0.75),
            scale=0.04,
            fg=(0.8, 1.0, 0.8, 1.0),
            shadow=(0, 0, 0, 0.8),
            shadowOffset=(0.0015, 0.0015),
            align=TextNode.ALeft,
            mayChange=True,
        )
        self._agl_label = OnscreenText(  # ← new
           text="",                     # populated by set_drone_agl
           parent=self._instructions_frame,
           pos=(0.03, -0.82),
           scale=0.04,
           fg=(0.8, 0.8, 1.0, 1.0),     # distinct color from status
           shadow=(0, 0, 0, 0.8),
           shadowOffset=(0.0015, 0.0015),
           align=TextNode.ALeft,
           mayChange=True,
       )
        self._destination_label = OnscreenText(
            text="Destination: --",
            parent=self._instructions_frame,
            pos=(0.03, -0.89),
            scale=0.04,
            fg=(1, 1, 1, 1),
            shadow=(0, 0, 0, 0.8),
            shadowOffset=(0.0015, 0.0015),
            align=TextNode.ALeft,
            mayChange=True,
        )
        self._queue_label = OnscreenText(
            text="Queue: []",
            parent=self._instructions_frame,
            pos=(0.03, -0.96),
            scale=0.04,
            fg=(1, 1, 1, 1),
            shadow=(0, 0, 0, 0.8),
            shadowOffset=(0.0015, 0.0015),
            align=TextNode.ALeft,
            mayChange=True,
        )

            self._weather_label = OnscreenText(
            text="WEATHER: CLEAR",
            parent=self._instructions_frame,
            pos=(0.03, -1.03),
            scale=0.04,
            fg=(0.7, 0.9, 1.0, 1.0),
            shadow=(0, 0, 0, 0.8),
            shadowOffset=(0.0015, 0.0015),
            align=TextNode.ALeft,
            mayChange=True,
        )

    def _build_log_panel(self):
        self._log_frame = DirectFrame(
            frameColor=(0, 0, 0, 0.65),
            frameSize=(0, 0.72, 0, 0.70),
            pos=(0.02, 0, 0.01),
            parent=self.base.a2dBottomLeft,
        )
        self._log_label = OnscreenText(
            text="",
            parent=self._log_frame,
            pos=(0.03, 0.66),
            scale=0.035,
            fg=(1, 1, 1, 1),
            shadow=(0, 0, 0, 0.8),
            shadowOffset=(0.0015, 0.0015),
            align=TextNode.ALeft,
            mayChange=True,
        )

    def _build_person_found_label(self):
        self._person_found_label = OnscreenText(
            text="",
            parent=self.base.aspect2d,
            pos=(0, 0),
            scale=0.12,
            fg=(0.2, 1, 0.2, 1),
            shadow=(0, 0, 0, 1),
            align=TextNode.ACenter,
            mayChange=True,
        )

    def _build_drone_label(self):
        self._drone_label_node = TextNode("drone-label")
        self._drone_label_node.setText("")
        self._drone_label_node.setAlign(TextNode.ACenter)
        self._drone_label_node.setTextColor(1, 1, 1, 1)
        self._drone_label_np = self.base.render.attachNewNode(self._drone_label_node)
        self._drone_label_np.setScale(1)
        self._drone_label_np.setBillboardPointEye()
        self._drone_label_np.setLightOff()
        self._drone_label_np.setBin("fixed", 100)
        self._drone_label_np.setDepthTest(False)
        self._drone_label_np.hide()

    # ------------------------------------------------------------------
    # PUBLIC API
    # ------------------------------------------------------------------

    def log(self, message):
        """Append message lines to the scroll feed. '>' prefixes the first line."""
        lines = message.split("\n")
        if lines:
            lines[0] = "> " + lines[0]
        for line in lines:
            self._log_lines.append(line)
        self._log_lines.append("")
        self._log_label.setText("\n".join(self._log_lines))

    def set_navigation_paused(self, paused):
        self._navigation_paused = paused

    def set_debug_enabled(self, enabled):
        self._debug_enabled = enabled

    def set_drone_agl(self, value):
        self._agl_label.setText(f"Target AGL: {value:.1f}")

    def set_weather_status(self, is_raining):
        """Update the persistent weather indicator."""
        if is_raining:
            self._weather_label.setText("WEATHER: RAINING")
            self._weather_label.setFg((1.0, 0.65, 0.65, 1.0))
        else:
            self._weather_label.setText("WEATHER: CLEAR")
            self._weather_label.setFg((0.7, 0.9, 1.0, 1.0))

    def set_searched_cells_count(self, searched, total=100):
        self._search_progress_label.setText(f"Cells Searched: {searched} / {total}")

    def set_battery(self, percent):
        """Show remaining mission time as a battery percentage (0–100).

        Color shifts from green to yellow to red as the budget depletes,
        giving the operator a fast visual cue without reading the number.
        """
        pct = max(0.0, min(100.0, percent))
        self._battery_label.setText(f"Battery Remaining: {pct:.0f}%")
        if pct > 50:
            self._battery_label.setFg((0.5, 1.0, 0.5, 1.0))
        elif pct > 20:
            self._battery_label.setFg((1.0, 0.9, 0.2, 1.0))
        else:
            self._battery_label.setFg((1.0, 0.35, 0.35, 1.0))

    def set_destination(self, wp):
        if wp is None:
            self._destination_label.setText("Destination: (queue empty)")
        else:
            self._destination_label.setText(
                f"Destination: {self._format_waypoint(wp)}"
            )

    def set_queue(self, waypoints):
        if not waypoints:
            self._queue_label.setText("Queue: []")
            return

        max_shown = 3
        shown = waypoints[:max_shown]
        lines = [f"Queue ({len(waypoints)}):"]
        for i, wp in enumerate(shown, 1):
            lines.append(f"  {i}. {self._format_waypoint_short(wp)}")
        if len(waypoints) > max_shown:
            lines.append(f"  + {len(waypoints) - max_shown} more")
        self._queue_label.setText("\n".join(lines))

    def _format_waypoint_short(self, wp):
        clearance = wp.z - self.get_terrain_z(wp.x, wp.y)
        return f"({wp.x:.0f},{wp.y:.0f},+{clearance:.0f})"

    # ------------------------------------------------------------------
    # PER-FRAME
    # ------------------------------------------------------------------

    def tick(self, dt, detections):
        self._status_label.setText(self.drone.vertical_state)

        for det in detections:
            if det.object_type != "person":
                continue
            key = id(det.object)
            if key in self._persons_seen:
                continue
            self._persons_seen.add(key)
            self._person_found_label.setText("PERSON FOUND!")
            self.log(f"Person detected at {self._format_position(det.position)}")

        self._update_drone_label()

    def _update_drone_label(self):
        if not self._debug_enabled:
            self._drone_label_np.hide()
            return

        pos = self.drone.position
        self._drone_label_np.setPos(pos + self.DRONE_LABEL_OFFSET)

        if self._navigation_paused:
            mode = "PAUSED"
        elif any(self.drone._keys.values()):
            mode = "MANUAL"
        else:
            mode = "AUTO"

        agl = pos.z + self.drone_bottom_offset - self.get_terrain_z(pos.x, pos.y)
        self._drone_label_node.setText(
            f"[{mode}]  ({pos.x:.1f}, {pos.y:.1f})  AGL {agl:.1f}"
        )
        self._drone_label_np.show()

    # ------------------------------------------------------------------
    # FORMATTING
    # ------------------------------------------------------------------

    def _format_waypoint(self, wp):
        clearance = wp.z - self.get_terrain_z(wp.x, wp.y)
        return f"({wp.x:.1f}, {wp.y:.1f}, +{clearance:.1f})"

    def _format_position(self, pos):
        return f"({pos.x:.1f}, {pos.y:.1f}, {pos.z:.1f})"
