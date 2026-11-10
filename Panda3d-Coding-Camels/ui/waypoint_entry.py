"""Waypoint coordinate entry: framed text field + confirm button, bottom-right."""
from direct.gui.DirectGui import DirectEntry, DirectButton, DirectFrame


class WaypointEntry:
    """Bottom-right coordinate entry widget.

    Wrapped in a DirectFrame so it reads as one unit (matching the HUD's
    panel style) and never overlaps the top-left instructions panel.
    """

    def __init__(self, base, task_mgr, on_submit, on_agl_change, on_error = None):
        self.task_mgr = task_mgr
        self.on_submit = on_submit
        self.on_agl_change = on_agl_change
        self.on_error = on_error if on_error is not None else print

        self._frame = DirectFrame(
            frameColor=(0, 0, 0, 0.65),
            frameSize=(-0.72, 0, 0, 0.28),
            pos=(-0.02, 0, 0.02),
            parent=base.a2dBottomRight,
        )

        # Row 1: waypoint entry (x, y)
        self.entry = DirectEntry(
            scale=0.06, initialText="0,0", numLines=1, width=6,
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
            applied_value = self.on_agl_change(value)
            if applied_value is not None:
                self.agl_entry.enterText(f"{applied_value:g}")
        except ValueError as e:
            self.on_error(f"Invalid AGL: {e}")

    def _submit(self, text=None):
        entered_with_keyboard = text is not None
        if text is None:
            text = self.entry.get()
        self.entry["focus"] = 0
        if entered_with_keyboard:
            self.task_mgr.remove("release_destination_entry_focus")
            self.task_mgr.doMethodLater(
                0.01,
                self._release_focus,
                "release_destination_entry_focus",
            )
        try:
            coords = [float(x.strip()) for x in text.split(",")]
            if len(coords) != 2:
                self.on_error("Invalid coordinates. Enter x,y.")
                return
            x, y = coords
            self.on_submit(x, y)
        except ValueError as e:
            self.on_error(f"Invalid input: {e}")

    def _release_focus(self, task):
        self.entry["focus"] = 0
        self.entry.guiItem.setFocus(False)
        return task.done
