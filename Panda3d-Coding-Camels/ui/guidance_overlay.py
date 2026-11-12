"""Persistent green (search) / red (excluded) cells on the minimap.
Display-only: subscribes to GuidanceApplied."""

from panda3d.core import CardMaker, LineSegs, TransparencyAttrib

from app.events import EventBus, GuidanceApplied, GuidanceCleared, CellSweepCompleted

# (fill rgba, outline rgba)
_STYLES = {
    "priority_area":  ((0.10, 0.90, 0.25, 0.45), (0.05, 1.00, 0.20, 1.0)),
    "exclude_region": ((0.90, 0.15, 0.15, 0.45), (1.00, 0.10, 0.10, 1.0)),
}


class GuidanceOverlay:
    def __init__(self, minimap, bus: EventBus):
        self._minimap = minimap
        self._root = minimap.aspect2d.attachNewNode("guidance-overlay")
        self._root.setBin("fixed", -2)
        self._cards = {}
        bus.subscribe(GuidanceApplied, self._on_applied)
        bus.subscribe(GuidanceCleared, lambda e: self.clear())
        bus.subscribe(CellSweepCompleted, self._on_cell_completed)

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

    def _on_cell_completed(self, e: CellSweepCompleted) -> None:
        """A searched cell is no longer pending, so drop its green card
        and let the gray 'searched' box underneath show."""
        card = self._cards.pop(e.bounds, None)
        if card is not None:
            card.removeNode()