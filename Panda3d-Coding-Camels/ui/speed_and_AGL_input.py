"""
Drone speed and AGL entries in the bottom-right.
"""
from direct.gui.DirectGui import DirectEntry, DirectButton, DirectFrame, DirectLabel


class SpeedAndAGLInput:
    """Bottom-right drone speed and AGL controls.

    Wrapped in a DirectFrame so it reads as one unit (matching the HUD's
    panel style) and never overlaps the top-left instructions panel.
    """

    MIN_SPEED = 1.0
    MAX_SPEED = 20.0

    def __init__(self, base, task_mgr, on_speed_change, on_agl_change, on_error=None):
        self.task_mgr = task_mgr
        self.on_speed_change = on_speed_change
        self.on_agl_change = on_agl_change
        self.on_error = on_error if on_error is not None else print

        self._frame = DirectFrame(
            frameColor=(0, 0, 0, 0.65),
            frameSize=(-0.72, 0, 0, 0.38),
            pos=(-0.02, 0, 0.02),
            parent=base.a2dBottomRight,
        )

        # Row 1: drone speed entry
        self.text = DirectLabel(
            text="Drone Speed (5-20)", parent=self._frame,
            pos=(-0.52, 0, 0.29),
            scale=0.045,
            text_fg=(1, 1, 1, 1),
            frameColor=(0, 0, 0, 0),
        )
        self.entry = DirectEntry(
            scale=0.06, initialText="12", numLines=1, width=6,
            parent=self._frame, command=self._submit,
        )
        self.entry.setPos(-0.68, 0, 0.19)
        self.button = DirectButton(
            text=("Confirm",), scale=0.05,
            parent=self._frame, pos=(-0.12, 0, 0.18),
            command=self._submit,
        )

        # Row 2: AGL entry
        self.agl_entry = DirectEntry(
            scale=0.06, initialText="30", numLines=1, width=4,
            parent=self._frame, command=self._submit_agl,
        )
        self.agl_entry.setPos(-0.68, 0, 0.07)
        self.agl_button = DirectButton(
            text=("Set AGL",), scale=0.05,
            parent=self._frame, pos=(-0.12, 0, 0.06),
            command=self._submit_agl,
        )

    def _submit_agl(self, text=None):
        if text is None:
            text = self.agl_entry.get()
        self.agl_entry["focus"] = 0
        try:
            value = float(text.strip())
            self.on_agl_change(value)
        except ValueError as e:
            self.on_error(f"Invalid AGL: {e}")

    def _submit(self, text=None):
        entered_with_keyboard = text is not None
        if text is None:
            text = self.entry.get()
        self.entry["focus"] = 0
        if entered_with_keyboard:
            self.task_mgr.remove("release_speed_entry_focus")
            self.task_mgr.doMethodLater(
                0.01,
                self._release_speed_focus,
                "release_speed_entry_focus",
            )
        try:
            value = float(text.strip())
            if not self.MIN_SPEED <= value <= self.MAX_SPEED:
                self.on_error("Drone speed must be \nbetween 1 and 20.")
                return
            self.on_speed_change(value)
        except ValueError:
            self.on_error("Invalid speed. Enter a number from 1 to 20.")

    def _release_speed_focus(self, task):
        self.entry["focus"] = 0
        self.entry.guiItem.setFocus(False)
        return task.done
