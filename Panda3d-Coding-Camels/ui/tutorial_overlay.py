"""In-simulation tutorial: a small paged panel that can be toggled with F1."""
from direct.gui.DirectGui import DirectFrame, DirectLabel, DirectButton
from panda3d.core import TextNode

# (title, body). Edit freely; "\n" starts a new line.
TUTORIAL_PAGES = [
    (
        "Welcome",
        "The drone searches the map automatically, starting with the\n"
        "cells most likely to contain the missing person based on the\n"
        "Last Known Position entered.\n"
        "Use Next / Back to read, or press F1 to hide this panel.",
    ),
    (
        "User Controls",
        "All user controls can be found and referenced\n"
        "on the display to the left of the screen"
    ),
    (
        "Obstacle avoidance (LIDAR)",
        "LIDAR scans ahead of the drone for buildings and\n"
        "other obstacles, and remembers what it finds.\n\n"
        "If something blocks the way, the drone plans a path\n"
        "around it. If there's no way around, it flies over.\n\n"
        "Rain shortens LIDAR range, so avoid it with care.",
    ),
    (
        "LIDAR limits",
        "If a waypoint is inside an obstacle, the drone stops\n"
        "and reports that the destination is blocked.\n\n"
        "Pressing T to take manual control cancels any\n"
        "avoidance maneuver in progress. LIDAR does not\n"
        "steer for you while navigation is paused.",
    ),
    (
        "Guiding the search",
        "Drag on the minimap to select an area, then choose:\n"
        "Priority  -  the drone searches this area sooner\n"
        "Blocked  -  the drone does not search this area\n"
        "Clear  -  removes your current selection only.\n"
        "Areas already marked stay as they are until marked otherwise",
    ),
        (
        "The search grid",
        "The map is split into a 10 x 10 grid. Each cell is ranked\n"
        "by how likely the missing person is to be there, based\n"
        "on their last known position, age, and mobility.\n\n"
        "The drone sweeps the most likely cells first, then\n"
        "moves on to the next most likly",
    ),
    (
        "Controls and status",
        "Battery  -  mission time left; at 0% the mission ends.\n"
        "Search Progress  -  how much of the grid is unsearched.\n\n"
        "Bottom-right box:\n"
        "Speed  -  5 to 50\n"
        "Altitude (AGL)  -  lower is closer but riskier.",
    ),
    (
        "Finding the person",
        "When the camera detects someone, the mission pauses and asks\n"
        "you to confirm the sighting. Confirm it to end the search.\n\n"
        "Esc  -  quit",
    ),
]


class TutorialOverlay:
    def __init__(self, base, pages=TUTORIAL_PAGES, on_close =None):
        self.base = base
        self.pages = pages
        self.index = 0
        self._on_close = on_close

        self.panel = DirectFrame(
            frameColor=(0.05, 0.09, 0.14, 0.95),   # a bit more opaque
            frameSize=(-0.62, 0.62, -0.34, 0.30),
            parent=base.a2dTopRight,                # anchor to top-right corner
        )
        self.panel.setPos(-0.66, 0, -0.36)          # inset from the corner
        self.panel.setBin("gui-popup", 100)
        self.panel.setDepthTest(False)
        self.panel.setDepthWrite(False)

        self.title = DirectLabel(
            text="", text_fg=(1, 1, 1, 1), text_align=TextNode.ALeft,
            frameColor=(0, 0, 0, 0), scale=0.055,
            pos=(-0.57, 0, 0.21), parent=self.panel,
        )
        self.body = DirectLabel(
            text="", text_fg=(0.85, 0.9, 0.95, 1), text_align=TextNode.ALeft,
            frameColor=(0, 0, 0, 0), scale=0.04,
            pos=(-0.57, 0, 0.12), parent=self.panel,
        )
        self.page_label = DirectLabel(
            text="", text_fg=(0.6, 0.7, 0.8, 1),
            frameColor=(0, 0, 0, 0), scale=0.032,
            pos=(0, 0, -0.27), parent=self.panel,
        )
        self.back_btn = DirectButton(
            text="Back", scale=0.04, pos=(-0.40, 0, -0.28),
            frameColor=(0.2, 0.3, 0.4, 1), text_fg=(1, 1, 1, 1),
            command=self.prev_page, parent=self.panel,
        )
        self.next_btn = DirectButton(
            text="Next", scale=0.04, pos=(0.30, 0, -0.28),
            frameColor=(0.12, 0.36, 0.58, 1), text_fg=(1, 1, 1, 1),
            command=self.next_page, parent=self.panel,
        )
        self.close_btn = DirectButton(
            text="X", scale=0.04, pos=(0.55, 0, 0.23),
            frameColor=(0.55, 0.15, 0.15, 1), text_fg=(1, 1, 1, 1),
            command=self.hide, parent=self.panel,
        )

        base.accept("f1", self.toggle)
        self._refresh()

    def _refresh(self):
        title, body = self.pages[self.index]
        self.title["text"] = title
        self.body["text"] = body
        self.page_label["text"] = f"{self.index + 1} / {len(self.pages)}"
        last = self.index == len(self.pages) - 1
        self.next_btn["text"] = "Done" if last else "Next"
        if self.index == 0:
            self.back_btn.hide()
        else:
            self.back_btn.show()

    def next_page(self):
        if self.index >= len(self.pages) - 1:
            self.hide()
            return
        self.index += 1
        self._refresh()

    def prev_page(self):
        if self.index > 0:
            self.index -= 1
            self._refresh()

    def show(self):
        self.panel.show()

    def hide(self):
        self.panel.hide()
        if self._on_close is not None:
            callback, self._on_close = self._on_close, None   # only fire once
            callback()

    def toggle(self):
        if self.panel.isHidden():
            self.show()
        else:
            self.hide()