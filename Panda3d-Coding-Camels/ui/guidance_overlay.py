"""Persistent red/green overlays on the minimap for applied guidance.

Display-only: subscribes to GuidanceApplied and draws one translucent card per
affected cell. A later guidance on the same cell replaces the earlier color.
"""

from panda3d.core import CardMaker, LineSegs, TransparencyAttrib

from app.events import EventBus, GuidanceApplied

_STYLES = {
    "priority_area":  ((0.10, 0.90, 0.25, 0.45), (0.05, 1.00, 0.20, 1.0)),   # green
    "exclude_region": ((0.90, 0.15, 0.15, 0.45), (1.00, 0.10, 0.10, 1.0)),   # red
}


class GuidanceOverlay:
    def __init__(self, minimap, bus: EventBus):
        self._minimap = minimap
        self._root = minimap.aspect2d.attachNewNode("guidance-overlay")
        self._root.setBin("fixed", -1)           # under selection rect and buttons
        self._cards = {}                         # cell bounds -> NodePath
        bus.subscribe(GuidanceApplied, self._on_applied)

    def clear(self) -> None:
        for card in self._cards.values():
            card.removeNode()
        self._cards.clear()

    def show(self) -> None:
        self._root.show()

    def hide(self) -> None:
        self._root.hide()

    def destroy(self) -> None:
        self.clear()
        self._root.removeNode()

    def _on_applied(self, e: GuidanceApplied) -> None:
        style = _STYLES.get(e.kind)
        if style is None:
            return
        for bounds in e.regions:
            old = self._cards.pop(bounds, None)
            if old is not None:
                old.removeNode()
            card = self._make_card(bounds, *style)
            if card is not None:
                self._cards[bounds] = card

    def _make_card(self, bounds, fill, outline):
        min_x, max_x, min_y, max_y = bounds
        s1 = self._minimap.world_to_screen(min_x, min_y)
        s2 = self._minimap.world_to_screen(max_x, max_y)
        if s1 is None or s2 is None:
            return None
        asp = self._minimap.aspect
        x1, x2 = sorted((s1.x * asp, s2.x * asp))
        z1, z2 = sorted((s1.y, s2.y))

        holder = self._root.attachNewNode("guidance-cell")

        cm = CardMaker("fill")
        cm.setFrame(x1, x2, z1, z2)
        fill_np = holder.attachNewNode(cm.generate())
        fill_np.setColor(*fill)
        fill_np.setTransparency(TransparencyAttrib.MAlpha)

        ls = LineSegs("outline")
        ls.setThickness(2.0)
        ls.setColor(*outline)
        ls.moveTo(x1, 0, z1)
        ls.drawTo(x2, 0, z1)
        ls.drawTo(x2, 0, z2)
        ls.drawTo(x1, 0, z2)
        ls.drawTo(x1, 0, z1)
        holder.attachNewNode(ls.create())

        return holder