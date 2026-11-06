"""Probability distribution over grid cells — KR-03, KR-04.

TODO: needs world.grid (not yet built). Team design pending.
"""


class ProbabilityMap:
    """Tracks likelihood the person is in each grid cell."""

    def __init__(self, grid):
        self.grid = grid

    def probability_of(self, col, row) -> float:
        raise NotImplementedError

    def mark_visited(self, col, row) -> None:
        raise NotImplementedError

    def boost_cells(self, cells, factor: float) -> None:
        raise NotImplementedError

    def zero_cells(self, cells) -> None:
        raise NotImplementedError
