"""Post-mission review overlay — KR-11."""
from direct.gui.DirectGui import (
    DirectFrame, DirectLabel, DirectButton, 
    DirectScrolledList, DirectButton
)
from panda3d.core import TextNode
from app.events import EventBus, MissionCompleted

_OUTCOME_LABELS = {
    "found":     "Person Found",
    "timeout":   "Time Limit Reached",
    "exhausted": "All Cells Searched",
}
_SUCCESS_OUTCOMES = {"found"}

class ReviewView:
    def __init__(self, events: EventBus, on_restart, mission_log):
        self.on_restart = on_restart
        self.mission_log = mission_log

        # Expanded frame to hold the log
        self.frame = DirectFrame(
            frameColor=(0.05, 0.05, 0.1, 0.95),
            frameSize=(-0.9, 0.9, -0.85, 0.85),
            pos=(0, 0, 0),
            parent=base.aspect2d,
        )
        self.title = DirectLabel(
            text="",
            text_fg=(1, 1, 1, 1),
            text_scale=0.12,
            pos=(0, 0, 0.7),
            parent=self.frame,
        )
        self.reason = DirectLabel(
            text="",
            text_fg=(0.9, 0.9, 0.9, 1),
            text_scale=0.065,
            pos=(0, 0, 0.55),
            parent=self.frame,
        )
        self.details = DirectLabel(
            text="",
            text_fg=(0.7, 0.7, 0.7, 1),
            text_scale=0.05,
            pos=(0, 0, 0.45),
            parent=self.frame,
        )
        
        # Log Scrolling List
        self.log_label = DirectLabel(
            text="Mission Log",
            text_fg=(0.5, 0.8, 1.0, 1),
            text_scale=0.06,
            pos=(0, 0, 0.32),
            parent=self.frame,
        )
        
        self.log_list = DirectScrolledList(
            parent=self.frame,
            pos=(0, 0, -0.2),
            frameSize=(-0.8, 0.8, -0.5, 0.5),
            frameColor=(0, 0, 0, 0.3),
            numItemsVisible=6,
            forceHeight=0.08,
            incButton_text="v",
            decButton_text="^",
            incButton_pos=(0.85, 0, -0.55),
            decButton_pos=(0.85, 0, 0.45),
        )
        # Customize the buttons visually
        for btn in (self.log_list.incButton, self.log_list.decButton):
            btn["frameColor"] = (0.2, 0.4, 0.6, 1)
            btn["text_fg"] = (1, 1, 1, 1)
            btn["scale"] = 0.05

        self.restart_btn = DirectButton(
            text="Restart Mission",
            text_scale=0.08,
            text_fg=(1, 1, 1, 1),
            text_pos=(0, -0.03),
            frameColor=(0.12, 0.36, 0.58, 1),
            frameSize=(-0.35, 0.35, -0.1, 0.1),
            pos=(0, 0, -0.7),
            parent=self.frame,
            command=self._restart,
            relief=1,
        )
        self.frame.hide()
        events.subscribe(MissionCompleted, self._on_mission_completed)

    def _on_mission_completed(self, event: MissionCompleted):
        is_success = event.outcome in _SUCCESS_OUTCOMES
        self.title["text"] = "Mission Success" if is_success else "Mission Failed"
        self.title["text_fg"] = (0.2, 1.0, 0.2, 1) if is_success else (1.0, 0.3, 0.3, 1)

        reason = _OUTCOME_LABELS.get(event.outcome, event.outcome.capitalize())
        self.reason["text"] = f"Reason: {reason}"
        self.details["text"] = f"Duration: {event.duration:.1f} seconds"
        self.populate_log(self.mission_log.get_formatted_entries())
        
        self.frame.show()

    def populate_log(self, formatted_entries: list[str]):
        """Called by App to fill the scrolling list with log strings."""
        # Clear old items — DirectScrolledList has no bulk remove,
        # so iterate the current items list and destroy each one.
        for item in list(self.log_list["items"]):
            self.log_list.removeItem(item)

        # Add new items
        for text in formatted_entries:
            lbl = DirectLabel(
                text=text,
                text_scale=0.04,
                text_fg=(0.9, 0.9, 0.9, 1),
                text_align=TextNode.ALeft,
                frameColor=(0, 0, 0, 0),
                pos=(-0.75, 0, 0),
            )
            self.log_list.addItem(lbl)

        self.log_list.refresh()

    def _restart(self):
        self.frame.hide()
        self.on_restart()
