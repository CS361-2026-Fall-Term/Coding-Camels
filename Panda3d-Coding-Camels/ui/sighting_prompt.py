"""Bottom screen prompt to confirm or deny a person sighting."""
from direct.gui.DirectGui import DirectFrame, DirectLabel, DirectButton

class SightingPrompt:
    def __init__(self, on_confirm, on_deny):
        self.on_confirm = on_confirm
        self.on_deny = on_deny

        # Container anchored to the bottom center of the screen
        self.frame = DirectFrame(
            frameColor=(0.05, 0.05, 0.1, 0.9),
            frameSize=(-0.6, 0.6, -0.08, 0.08),
            pos=(0, 0, -0.8),
            parent=base.aspect2d,
        )
        self.label = DirectLabel(
            text="Person detected! Confirm sighting?",
            text_fg=(1, 1, 1, 1),
            text_scale=0.05,
            pos=(0, 0, 0.02),
            parent=self.frame,
        )
        self.confirm_btn = DirectButton(
            text="Confirm (Y)",
            text_scale=0.05,
            frameColor=(0.2, 0.6, 0.2, 1),
            frameSize=(-0.15, 0.15, -0.04, 0.04),
            pos=(-0.2, 0, -0.04),
            parent=self.frame,
            command=self._confirm,
            relief=1,
        )
        self.deny_btn = DirectButton(
            text="Deny (N)",
            text_scale=0.05,
            frameColor=(0.6, 0.2, 0.2, 1),
            frameSize=(-0.15, 0.15, -0.04, 0.04),
            pos=(0.2, 0, -0.04),
            parent=self.frame,
            command=self._deny,
            relief=1,
        )
        self.frame.hide()

    def _confirm(self):
        self.on_confirm()

    def _deny(self):
        self.on_deny()

    def show(self):
        self.frame.show()
        base.accept("y", self._confirm)
        base.accept("n", self._deny)

    def hide(self):
        self.frame.hide()
        base.ignore("y")
        base.ignore("n")
