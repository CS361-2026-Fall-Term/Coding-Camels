"""Post-mission review overlay — KR-11."""
from direct.gui.DirectGui import (
    DirectFrame, DirectLabel, DirectButton, 
    DirectScrolledFrame
)
from direct.gui.OnscreenText import OnscreenText
from panda3d.core import TextNode
from app.events import EventBus, MissionCompleted


_OUTCOME_LABELS = {
    "found":     "Person Found",
    "timeout":   "Battery Depleted",
    "exhausted": "Search Area Exhausted",
}
_SUCCESS_OUTCOMES = {"found"}


class ReviewView:
    def __init__(self, events: EventBus, on_restart, mission_log):
        self.on_restart = on_restart
        self.mission_log = mission_log

        self.frame = DirectFrame(
            frameColor=(0.05, 0.05, 0.1, 0.95),
            frameSize=(-0.9, 0.9, -0.85, 0.85),
            pos=(0, 0, 0),
            parent=base.aspect2d,
        )
        
        # --- Header Info ---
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
            text_fg=(0.9, 0.9, 0.9, 1),       # Matched to Reason
            text_scale=0.05,
            pos=(0, 0, 0.45),
            parent=self.frame,
        )
        
        # --- Log Header ---
        DirectLabel(
            text="Mission Log",
            text_fg=(0.9, 0.9, 0.9, 1),       # Matched to Reason
            text_scale=0.06,
            pos=(0, 0, 0.3),
            frameColor=(0, 0, 0, 0),
            parent=self.frame,
        )

        # --- Scrolled Frame (Virtual Canvas) ---
        self.log_frame = DirectScrolledFrame(
            parent=self.frame,
            pos=(0, 0, -0.15),
            frameSize=(-0.8, 0.8, -0.35, 0.35),
            canvasSize=(-0.8, 0.8, -1.0, 0.35), 
            frameColor=(0, 0, 0, 0),          # Transparent to blend with main frame
            scrollBarWidth=0.04,
            
            # Muted gray scrollbars so they don't distract from the text
            verticalScroll_frameColor=(0.2, 0.2, 0.2, 1),
            verticalScroll_thumb_frameColor=(0.5, 0.5, 0.5, 1),
            horizontalScroll_frameColor=(0.2, 0.2, 0.2, 1),
            horizontalScroll_thumb_frameColor=(0.5, 0.5, 0.5, 1),
        )
        self.log_text = None

        self.quit_btn = DirectButton(
                text="Quit",
                text_scale=0.08,
                text_fg=(1, 1, 1, 1),
                text_pos=(0, -0.03),
                frameColor=(0.5, 0.2, 0.2, 1),   # reddish so it reads as "exit"
                frameSize=(-0.35, 0.35, -0.1, 0.1),
                pos=(0, 0, -0.7),
                parent=self.frame,
                command=self._quit,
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
        if self.log_text is not None:
            self.log_text.removeNode()
            self.log_text = None

        canvas = self.log_frame.getCanvas()
        # Blank line between entries = visible gap without needing
        # a TextNode line-spacing property (which doesn't exist).
        full_text = "\n\n".join(formatted_entries)

        text_node = TextNode("mission_log_text")
        text_node.setText(full_text)
        text_node.setAlign(TextNode.ALeft)
        text_node.setTextColor(0.9, 0.9, 0.9, 1)
        # No setLineSpacing — that method doesn't exist on TextNode.

        np = canvas.attachNewNode(text_node)
        np.setScale(0.04)
        np.setPos(-0.75, 0, 0.28)
        np.setDepthTest(False)       
        np.setDepthWrite(False)     
        np.setBin("fixed", 100)    
        np.setLightOff()
        self.log_text = np

        # Canvas height: each entry now occupies 2 rendered lines
        # (the text line + the blank spacer). Height per line ≈ text scale.
        lines_per_entry = 2
        line_height = 0.045
        needed_height = len(formatted_entries) * lines_per_entry * line_height + 0.1
        new_bottom = 0.35 - needed_height
        self.log_frame["canvasSize"] = (-0.8, 0.8, new_bottom, 0.35)

    def _quit(self):
        self.frame.hide()
        self.on_restart()
