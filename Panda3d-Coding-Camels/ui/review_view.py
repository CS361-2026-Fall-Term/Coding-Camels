"""Post-mission review overlay — KR-11."""
from direct.gui.DirectGui import DirectFrame, DirectLabel, DirectButton
from app.events import EventBus, MissionCompleted


# Reasons shown below the primary success/failure title.
_OUTCOME_LABELS = {
    "found":     "Person Found",
    "timeout":   "Time Limit Reached",
    "exhausted": "Search Area Exhausted",
}

# Anything in this set counts as a win. Everything else is a failure.
# Adding a new outcome (e.g., "recalled") defaults to failure unless
# explicitly added here.
_SUCCESS_OUTCOMES = {"found"}


class ReviewView:
    def __init__(self, events: EventBus, on_restart):
        self.on_restart = on_restart

        self.frame = DirectFrame(
            frameColor=(0.05, 0.05, 0.1, 0.9),
            frameSize=(-0.8, 0.8, -0.55, 0.55),
            pos=(0, 0, 0),
            parent=base.aspect2d,
        )
        self.title = DirectLabel(
            text="",
            text_fg=(1, 1, 1, 1),
            text_scale=0.12,
            pos=(0, 0, 0.3),
            parent=self.frame,
        )
        self.reason = DirectLabel(
            text="",
            text_fg=(0.9, 0.9, 0.9, 1),
            text_scale=0.065,
            pos=(0, 0, 0.1),
            parent=self.frame,
        )
        self.details = DirectLabel(
            text="",
            text_fg=(0.7, 0.7, 0.7, 1),
            text_scale=0.05,
            pos=(0, 0, -0.05),
            parent=self.frame,
        )
        self.restart_btn = DirectButton(
            text="Restart Mission",
            text_scale=0.08,
            text_fg=(1, 1, 1, 1),
            text_pos=(0, -0.03),
            frameColor=(0.12, 0.36, 0.58, 1),
            frameSize=(-0.35, 0.35, -0.1, 0.1),
            pos=(0, 0, -0.3),
            parent=self.frame,
            command=self._restart,
            relief=1,
        )
        self.frame.hide()
        events.subscribe(MissionCompleted, self._on_mission_completed)

    def _on_mission_completed(self, event: MissionCompleted):
        is_success = event.outcome in _SUCCESS_OUTCOMES

        # Primary signal: Success / Failure, colored.
        self.title["text"] = "Mission Success" if is_success else "Mission Failed"
        self.title["text_fg"] = (0.2, 1.0, 0.2, 1) if is_success else (1.0, 0.3, 0.3, 1)

        # Secondary: why.
        reason = _OUTCOME_LABELS.get(event.outcome, event.outcome.capitalize())
        self.reason["text"] = f"Reason: {reason}"

        # Tertiary: how long it ran.
        self.details["text"] = f"Duration: {event.duration:.1f} seconds"

        self.frame.show()

    def _restart(self):
        self.frame.hide()
        self.on_restart()
