"""Search planner — KR-06. Chooses the next waypoint."""


class SearchPlanner:
    """Consumes ProbabilityMap, produces the next waypoint.

    TODO: algorithm decision with team. Candidates:
        - greedy (highest probability cell)
        - lawnmower coverage over the probability map
        - frontier-based (borders of visited regions)
    """

    def next_goal(self, probability_map):
        raise NotImplementedError

    def is_complete(self, probability_map) -> bool:
        raise NotImplementedError
