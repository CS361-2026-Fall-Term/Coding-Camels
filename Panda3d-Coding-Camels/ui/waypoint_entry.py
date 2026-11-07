"""Waypoint coordinate entry: text field + confirm button."""
from direct.gui.DirectGui import DirectEntry, DirectButton


class WaypointEntry:
    """A DirectEntry + DirectButton for enqueueing a waypoint.

    Parses "x,y,z" text, then calls `on_submit(x, y, z)`. The callback does
    the semantic work (terrain snapping, enqueue, HUD update, marker refresh).
    The widget only captures and validates input.
    """

    def __init__(self, base, task_mgr, on_submit):
        self.task_mgr = task_mgr
        self.on_submit = on_submit

        self.entry = DirectEntry(
            scale=0.07,
            initialText="0,0,0",
            numLines=1,
            parent=base.a2dTopLeft,
            command=self._submit,
        )
        self.entry.setPos(0.08, -0.12, -0.4)

        self.button = DirectButton(
            text=("Confirm",),
            scale=0.05,
            parent=base.a2dTopLeft,
            pos=(0.9, -0.12, -0.4),
            command=self._submit,
        )

    def _submit(self, text=None):
        """Called by either the button (text=None) or the entry (text=<value>)."""
        entered_with_keyboard = text is not None
        if text is None:
            text = self.entry.get()
        self.entry["focus"] = 0
        if entered_with_keyboard:
            # DirectEntry reclaims focus on the same event that fired command.
            # Release it again after that event completes so WASD keeps working.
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
