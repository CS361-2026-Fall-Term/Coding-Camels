"""Mission controller — the state machine (KR-06, KR-08, KR-11).

TODO: this is the largest design decision in the mission layer.
Team discussion needed on:
    - State transitions (who drives them, in what order)
    - Whether the tick orchestration stays here or in NavigationController
    - How search_planner.next_goal() integrates with the existing route system
"""
from enum import Enum

from app.events import EventBus


class MissionState(Enum):
    IDLE = "idle"
    SEARCHING = "searching"
    FOUND = "found"
    COMPLETED = "completed"
    REVIEW = "review"


class MissionController:
    """Owns the mission lifecycle. Currently a stub — not constructed by App."""

    def __init__(self, events: EventBus):
        self.events = events
        self.state = MissionState.IDLE

    def start_mission(self, scenario) -> None:
        raise NotImplementedError("MissionController.start_mission — team design pending")

    def tick(self, dt: float) -> None:
        raise NotImplementedError("MissionController.tick — team design pending")
