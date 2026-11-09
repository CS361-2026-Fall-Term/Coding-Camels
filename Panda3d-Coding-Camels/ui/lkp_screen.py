"""Pre-simulation Corvallis LKP entry screen."""
from direct.gui.DirectGui import DirectEntry, DirectFrame, DirectLabel, DirectButton

from world.map_selection import coordinate_limits, parse_lkp


class LKPScreen:
    def __init__(self, base, on_submit):
        self.base = base
        self.on_submit = on_submit
        base.setBackgroundColor(0.055, 0.085, 0.13, 1)

        self.panel = DirectFrame(
            frameColor=(0.93, 0.95, 0.97, 1),
            frameSize=(-1.18, 1.18, -0.91, 0.94),
            pos=(0, 0, 0.02),
            parent=base.aspect2d,
        )
        self.title = DirectLabel(
            text="Missing Person Drone Simulation",
            text_fg=(0.08, 0.16, 0.25, 1),
            scale=0.075, pos=(0, 0, 0.66), parent=self.panel,
        )
        self.byline = DirectLabel(
            text="BY THE CODING CAMELS",
            text_fg=(0.25, 0.38, 0.5, 1),
            scale=0.034, pos=(0, 0, 0.51), parent=self.panel,
        )
        self.prompt = DirectLabel(
            text="Enter the missing person's last known position\n"
                 "in latitude, longitude (decimal degrees)",
            text_fg=(0.12, 0.18, 0.24, 1),
            scale=0.043, pos=(0, 0, 0.25), parent=self.panel,
        )
        south, west, north, east = coordinate_limits()
        self.range_label = DirectLabel(
            text=f"Coverage: {south:.5f}, {west:.5f}  to  {north:.5f}, {east:.5f}",
            text_fg=(0.28, 0.34, 0.4, 1),
            scale=0.032, pos=(0, 0, 0.08), parent=self.panel,
        )
        self.entry = DirectEntry(
            initialText="44.6000, -123.3000",
            scale=0.065,
            pos=(-0.72, 0, -0.16),
            numLines=1,
            width=22,
            focus=1,
            frameColor=(1, 1, 1, 1),
            text_fg=(0.08, 0.12, 0.16, 1),
            parent=self.panel,
            command=self.submit,
        )
        self.button = DirectButton(
            text="Start Simulation",
            text_fg=(1, 1, 1, 1),
            frameColor=(0.12, 0.36, 0.58, 1),
            scale=0.052,
            pos=(0, 0, -0.42),
            parent=self.panel,
            command=self.submit,
        )
        self.error = DirectLabel(
            text="", text_fg=(0.72, 0.12, 0.12, 1),
            scale=0.034, pos=(0, 0, -0.60), parent=self.panel,
        )

    def submit(self, *_):
        try:
            selection = parse_lkp(self.entry.get())
        except ValueError as exc:
            self.error["text"] = str(exc)
            return
        self.panel.destroy()
        self.on_submit(selection)
