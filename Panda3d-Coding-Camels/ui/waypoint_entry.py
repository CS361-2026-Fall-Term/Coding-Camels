"""Waypoint coordinate entry: framed text field + confirm button, bottom-right."""
from direct.gui.DirectGui import DirectEntry, DirectButton, DirectFrame


class WaypointEntry:
    """Bottom-right coordinate entry widget.

    Wrapped in a DirectFrame so it reads as one unit (matching the HUD's
    panel style) and never overlaps the top-left instructions panel.
    """

    def __init__(self, base, task_mgr, on_submit):
        self.task_mgr = task_mgr
        self.on_submit = on_submit

        self._frame = DirectFrame(
            frameColor=(0, 0, 0, 0.65),
            frameSize=(-0.72, 0, 0, 0.14),
            pos=(-0.02, 0, 0.02),
            parent=base.a2dBottomRight,
        )

        self.entry = DirectEntry(
            scale=0.07,
            initialText="0,0,0",
            numLines=1,
            width=8,
            parent=self._frame,
            command=self._submit,
        )
        self.entry.setPos(-0.68, 0, 0.07)

        self.button = DirectButton(
            text=("Confirm",),
            scale=0.05,
            parent=self._frame,
            pos=(-0.12, 0, 0.05),
            command=self._submit,
        )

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
            if len(coords) != 3:
                print("Please enter exactly three coordinates.")
                return
            x, y, z = coords
            self.on_submit(x, y, z)
        except ValueError as e:
            print(f"Invalid input: {e}")

    def _release_focus(self, task):
        self.entry["focus"] = 0
        self.entry.guiItem.setFocus(False)
        return task.done
