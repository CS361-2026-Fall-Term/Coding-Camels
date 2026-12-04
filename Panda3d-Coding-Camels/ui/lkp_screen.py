"""Pre-simulation Corvallis LKP entry screen."""
from direct.gui.DirectGui import DirectEntry, DirectFrame, DirectLabel, DirectButton, DirectCheckButton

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
        self.age_label = DirectLabel(
            text="Age (years)",
            text_fg=(0.12, 0.18, 0.24, 1),
            scale=0.036, pos=(-0.42, 0, -0.29), parent=self.panel,
        )
        self.age_entry = DirectEntry(
            initialText="30",
            scale=0.05,
            pos=(-0.58, 0, -0.39),
            numLines=1,
            width=8,
            frameColor=(1, 1, 1, 1),
            text_fg=(0.08, 0.12, 0.16, 1),
            parent=self.panel,
            command=self.submit,
        )
        self.mobility_label = DirectLabel(
            text="Mobility (0 = none, 1 = highest)",
            text_fg=(0.12, 0.18, 0.24, 1),
            scale=0.036, pos=(0.45, 0, -0.29), parent=self.panel,
        )
        self.mobility_entry = DirectEntry(
            initialText="1.0",
            scale=0.05,
            pos=(0.28, 0, -0.39),
            numLines=1,
            width=8,
            frameColor=(1, 1, 1, 1),
            text_fg=(0.08, 0.12, 0.16, 1),
            parent=self.panel,
            command=self.submit,
        )

        self.battery_label = DirectLabel(
            text="Battery duration (seconds)",
            text_fg=(0.12, 0.18, 0.24, 1),
            scale=0.036, pos=(0, 0, -0.47), parent=self.panel,
        )
        self.battery_entry = DirectEntry(
            initialText="600",
            scale=0.05,
            pos=(-0.24, 0, -0.56),
            numLines=1,
            width=8,
            frameColor=(1, 1, 1, 1),
            text_fg=(0.08, 0.12, 0.16, 1),
            parent=self.panel,
            command=self.submit,
        )
        self.battery_range_label = DirectLabel(
            text="Accepted range: 10–600 seconds",
            text_fg=(0.28, 0.34, 0.4, 1),
            scale=0.029, pos=(0.45, 0, -0.55), parent=self.panel,
        )

        self.tutorial_check = DirectCheckButton(
            text="Show tutorial during simulation",
            text_fg=(0.12, 0.18, 0.24, 1),
            scale=0.045,
            pos=(0, 0, -0.64),
            indicatorValue=0,          # set to 1 to default to checked
            boxPlacement="left",
            boxBorder=0.08,
            boxRelief=None,
            frameColor=(1, 1, 1, 1),
            parent=self.panel,
        )
        self.rain_check = DirectCheckButton(
            text="Rainy weather (on/off)",
            text_fg=(0.12, 0.18, 0.24, 1),
            scale=0.045,
            pos=(0, 0, -0.71),
            indicatorValue=0,          # set to 1 to default to checked
            boxPlacement="left",
            boxBorder=0.08,
            boxRelief=None,
            frameColor=(1, 1, 1, 1),
            parent=self.panel,
        )
        self.button = DirectButton(
            text="Start Simulation",
            text_fg=(1, 1, 1, 1),
            frameColor=(0.12, 0.36, 0.58, 1),
            scale=0.052,
            pos=(0, 0, -0.79),
            parent=self.panel,
            command=self.submit,
        )
        self.error = DirectLabel(
            text="", text_fg=(0.72, 0.12, 0.12, 1),
            scale=0.028, pos=(0, 0, -0.87),
            parent=self.panel,
        )

    def submit(self, *_):
        errors = []
        selection = None
        age = None
        mobility = None
        battery_duration = None

        try:
            selection = parse_lkp(self.entry.get())
        except ValueError as exc:
            message = str(exc)
            if "could not convert" in message:
                message = "Enter latitude and longitude as decimal numbers."
            errors.append(f"Coordinates: {message}")

        try:
            age = float(self.age_entry.get())
            if not age.is_integer() or not 1 <= age <= 100:
                errors.append("Age must be a whole number from 1 to 100.")
            else:
                age = int(age)
        except ValueError:
            errors.append("Age must be a whole number from 1 to 100.")

        try:
            mobility = float(self.mobility_entry.get())
            if not 0.0 <= mobility <= 1.0:
                errors.append("Mobility must be a number from 0 to 1.")
        except ValueError:
            errors.append("Mobility must be a number from 0 to 1.")

        try:
            battery_duration = float(self.battery_entry.get())
            if not 10.0 <= battery_duration <= 600.0:
                errors.append("Battery duration must be between 10 and 600 seconds.")
        except ValueError:
            errors.append("Battery duration must be a number from 10 to 600 seconds.")

        self.error["text"] = "\n".join(errors)
        if errors:
            return
        show_tutorial = bool(self.tutorial_check["indicatorValue"])
        is_raining = bool(self.rain_check["indicatorValue"])
        print("LKP: show_tutorial =", show_tutorial)
        self.panel.destroy()
        self.on_submit(selection, age, mobility, show_tutorial, is_raining, battery_duration)
