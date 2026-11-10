"""Operator guidance via the minimap: drag a rectangle, then choose
"Search Area" or "Exclude Area".

Display-only: it publishes GuidanceReceived on the bus and nothing else.
Whether the guidance is accepted is the mission layer's call (it answers
with GuidanceApplied).
"""

from direct.gui.DirectGui import DirectButton
from panda3d.core import (
    CardMaker, MouseButton, TextNode, TransparencyAttrib,
)

from app.events import EventBus, GuidanceReceived

_SEARCH = (0.15, 0.60, 0.25, 0.9)
_EXCLUDE = (0.70, 0.20, 0.20, 0.9)
_NEUTRAL = (0.25, 0.25, 0.25, 0.9)
_DIM = (0.15, 0.15, 0.15, 0.5)
_SELECTION = (1.0, 0.9, 0.2, 0.25)


class MinimapGuidance:
    def __init__(self, minimap, bus: EventBus, min_size: float = 10.0):
        self._minimap = minimap
        self._bus = bus
        self._mw = minimap.mouse_watcher
        self._min_size = min_size       # world units; ignores accidental clicks

        self._anchor = None             # world (x, y) where the drag began
        self._corner = None             # world (x, y) of the current drag point
        self._bounds = None             # committed (min_x, max_x, min_y, max_y)
        self._dragging = False
        self._was_down = False

        # Selection rectangle (created before the buttons so it draws under them).
        cm = CardMaker("minimap-selection")
        cm.setFrame(0, 1, 0, 1)
        self._rect = minimap.aspect2d.attachNewNode(cm.generate())
        self._rect.setColor(*_SELECTION)
        self._rect.setTransparency(TransparencyAttrib.MAlpha)
        self._rect.setBin("fixed", 0)
        self._rect.hide()

        # Buttons, bottom-left of the minimap window.
        self._root = minimap.aspect2d.attachNewNode("minimap-guidance")
        self._root.setBin("fixed", 10)
        w, h, gap = 0.34, 0.09, 0.02
        x = -minimap.aspect + 0.05
        z = -0.95
        self._search_btn = self._make_button("Search Area", x, z, w, h,
                                             self._submit, ["priority_area"])
        self._exclude_btn = self._make_button("Exclude Area", x + w + gap, z, w, h,
                                              self._submit, ["exclude_region"])
        self._clear_btn = self._make_button("Clear", x + 2 * (w + gap), z, 0.2, h,
                                            self.clear, [])
        self._refresh_buttons()

    # -- called each frame by the composition root ---------------------------
    def tick(self) -> None:
        mw = self._mw
        down = mw.isButtonDown(MouseButton.one())

        if mw.hasMouse():
            mouse = mw.getMouse()
            if down and not self._was_down and not mw.isOverRegion():
                # New drag (and the click didn't land on a button).
                p = self._minimap.screen_to_world(mouse)
                if p:
                    self._anchor, self._corner = p, None
                    self._bounds = None
                    self._dragging = True
                    self._refresh_buttons()
            elif down and self._dragging:
                p = self._minimap.screen_to_world(mouse)
                if p:
                    self._corner = p
                    self._draw(self._anchor, self._corner)

        if self._dragging and not down:
            self._dragging = False
            self._finish_drag()

        self._was_down = down

    def clear(self) -> None:
        self._anchor = self._corner = self._bounds = None
        self._dragging = False
        self._rect.hide()
        self._refresh_buttons()

    def show(self) -> None:
        self._root.show()

    def hide(self) -> None:
        self._root.hide()

    def destroy(self) -> None:
        for b in (self._search_btn, self._exclude_btn, self._clear_btn):
            b.destroy()
        self._root.removeNode()
        self._rect.removeNode()

    # -- internal ------------------------------------------------------------
    def _make_button(self, label, x, z, w, h, command, extra):
        return DirectButton(
            parent=self._root,
            text=label,
            text_scale=0.045,
            text_fg=(1, 1, 1, 1),
            text_align=TextNode.ACenter,
            text_pos=(w / 2, h * 0.3),
            frameSize=(0, w, 0, h),
            frameColor=_DIM,
            relief=1,
            pos=(x, 0, z),
            command=command,
            extraArgs=extra,
            pressEffect=1,
        )

    def _finish_drag(self) -> None:
        if self._anchor is None or self._corner is None:
            self.clear()
            return
        (x1, y1), (x2, y2) = self._anchor, self._corner
        if abs(x2 - x1) < self._min_size or abs(y2 - y1) < self._min_size:
            self.clear()
            return
        self._bounds = (min(x1, x2), max(x1, x2), min(y1, y2), max(y1, y2))
        self._refresh_buttons()

    def _submit(self, kind: str) -> None:
        if self._bounds is None:
            return
        self._bus.emit(GuidanceReceived(
            kind=kind, bounds=self._bounds, note="minimap selection"))
        self.clear()

    def _refresh_buttons(self) -> None:
        has = self._bounds is not None
        for btn, color in ((self._search_btn, _SEARCH),
                           (self._exclude_btn, _EXCLUDE),
                           (self._clear_btn, _NEUTRAL)):
            btn["state"] = "normal" if has else "disabled"
            btn["frameColor"] = color if has else _DIM

    def _draw(self, a, b) -> None:
        """Place the selection card from two world-space corners."""
        s1 = self._minimap.world_to_screen(*a)
        s2 = self._minimap.world_to_screen(*b)
        if s1 is None or s2 is None:
            self._rect.hide()
            return
        asp = self._minimap.aspect
        x1, x2 = sorted((s1.x * asp, s2.x * asp))
        z1, z2 = sorted((s1.y, s2.y))
        self._rect.setPos(x1, 0, z1)
        self._rect.setScale(max(x2 - x1, 1e-4), 1, max(z2 - z1, 1e-4))
        self._rect.show()