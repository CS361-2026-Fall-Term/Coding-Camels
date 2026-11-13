"""Blue box on the cell being swept, gray boxes on cells already swept.
Display-only: subscribes to the Cell* events and draws cards on the minimap."""

from panda3d.core import CardMaker, LineSegs, TransparencyAttrib

from app.events import (
    EventBus, CellSweepStarted, CellSweepCompleted, CellSweepAbandoned,
)

_SEARCHED = ((0.45, 0.45, 0.45, 0.50), (0.30, 0.30, 0.30, 1.0))   # gray
_CURRENT = ((0.15, 0.45, 1.00, 0.40), (0.20, 0.55, 1.00, 1.0))    # blue


class SearchProgressOverlay:
    def __init__(self, minimap, bus: EventBus):
        self._minimap = minimap
        # Gray sits under the red/green guidance layer; blue sits over it so
        # the active cell is always visible.
        self._searched_root = minimap.aspect2d.attachNewNode("searched-cells")
        self._searched_root.setBin("fixed", -3)
        self._current_root = minimap.aspect2d.attachNewNode("current-cell")
        self._current_root.setBin("fixed", -1)

        self._searched = {}      # (col, row) -> NodePath
        self._current = None     # (key, NodePath) or None

        bus.subscribe(CellSweepStarted, self._on_started)
        bus.subscribe(CellSweepCompleted, self._on_completed)
        bus.subscribe(CellSweepAbandoned, self._on_abandoned)

    def clear(self) -> None:
        self._remove_current()
        for card in self._searched.values():
            card.removeNode()
        self._searched.clear()

    def show(self) -> None:
        self._searched_root.show()
        self._current_root.show()

    def hide(self) -> None:
        self._searched_root.hide()
        self._current_root.hide()

    def destroy(self) -> None:
        self.clear()
        self._searched_root.removeNode()
        self._current_root.removeNode()

    # -- event handlers -------------------------------------------------------
    def _on_started(self, e: CellSweepStarted) -> None:
        self._remove_current()
        card = self._make_card(self._current_root, e.bounds, *_CURRENT)
        if card is not None:
            self._current = ((e.col, e.row), card)

    def _on_completed(self, e: CellSweepCompleted) -> None:
        if self._current and self._current[0] == (e.col, e.row):
            self._remove_current()
        old = self._searched.pop((e.col, e.row), None)
        if old is not None:
            old.removeNode()
        card = self._make_card(self._searched_root, e.bounds, *_SEARCHED)
        if card is not None:
            self._searched[(e.col, e.row)] = card

    def _on_abandoned(self, e: CellSweepAbandoned) -> None:
        if self._current and self._current[0] == (e.col, e.row):
            self._remove_current()

    # -- drawing ---------------------------------------------------------------
    def _remove_current(self) -> None:
        if self._current:
            self._current[1].removeNode()
            self._current = None

    def _make_card(self, root, bounds, fill, outline):
        min_x, max_x, min_y, max_y = bounds
        s1 = self._minimap.world_to_screen(min_x, min_y)
        s2 = self._minimap.world_to_screen(max_x, max_y)
        if s1 is None or s2 is None:
            return None
        asp = self._minimap.aspect
        x1, x2 = sorted((s1.x * asp, s2.x * asp))
        z1, z2 = sorted((s1.y, s2.y))

        holder = root.attachNewNode("cell")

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