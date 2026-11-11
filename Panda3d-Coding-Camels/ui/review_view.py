"""Post-mission review overlay — KR-11."""
from direct.gui.DirectGui import DirectFrame, DirectLabel, DirectButton
from app.events import EventBus, MissionCompleted


_OUTCOME_LABELS = {
    "found":     ("Person Found", (0.2, 1.0, 0.2, 1)),   # green
    "timeout":   ("Time Limit Reached", (1.0, 0.4, 0.2, 1)),   # orange
    "exhausted": ("All Cells Searched", (1.0, 0.3, 0.3, 1)),   # red
}


class ReviewView:
    def __init__(self, events: EventBus, on_restart):
        self.on_restart = on_restart

        self.frame = DirectFrame(
            frameColor=(0.05, 0.05, 0.1, 0.9),
            frameSize=(-0.8, 0.8, -0.5, 0.5),
            pos=(0, 0, 0),
            parent=base.aspect2d,
        )
        self.title = DirectLabel(
            text="Mission Status: Completed",
            text_fg=(1, 1, 1, 1),
            text_scale=0.09,
            pos=(0, 0, 0.3),
            parent=self.frame,
        )
        self.reason = DirectLabel(
            text="",
            text_fg=(1, 1, 1, 1),
            text_scale=0.07,
            pos=(0, 0, 0.12),
            parent=self.frame,
        )
        self.details = DirectLabel(
            text="",
            text_fg=(0.8, 0.8, 0.8, 1),
            text_scale=0.055,
            pos=(0, 0, -0.05),
            parent=self.frame,
        )
        self.restart_btn = DirectButton(
            text="Restart Mission",
            text_scale=0.08,                   # Larger text
            text_fg=(1, 1, 1, 1),
            text_pos=(0, -0.03),               # Center text vertically
            frameColor=(0.12, 0.36, 0.58, 1),
            frameSize=(-0.35, 0.35, -0.1, 0.1), # Explicit size: 0.7 wide, 0.2 tall
            pos=(0, 0, -0.25),
            parent=self.frame,
            command=self._restart,
            relief=1,                          # Adds a nice 3D button press effect
        )
        self.frame.hide()
        events.subscribe(MissionCompleted, self._on_mission_completed)

    def _on_mission_completed(self, event: MissionCompleted):
        label, color = _OUTCOME_LABELS.get(
            event.outcome,
            (event.outcome.capitalize(), (1, 1, 1, 1)),
        )
        self.reason["text"] = f"Reason: {label}"
        self.reason["text_fg"] = color
        self.details["text"] = f"Duration: {event.duration:.1f} seconds"
        self.frame.show()

    def _restart(self):
        self.frame.hide()
        self.on_restart()
