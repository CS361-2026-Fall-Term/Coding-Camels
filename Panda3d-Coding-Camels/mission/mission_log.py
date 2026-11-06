"""Mission log — records events for KR-11 post-mission review."""
import time
from dataclasses import dataclass, field

from app.events import (
    EventBus, PersonDetected, WaypointReached, ObstacleBlocked,
    GuidanceReceived, GuidanceApplied, MissionStarted, MissionCompleted,
)


@dataclass
class LogEntry:
    timestamp: float
    event: object


class MissionLog:
    """Subscribes to every meaningful event and appends them in order.

    This is the full implementation — it's just event subscription and
    a list. The review view (ui/review_view.py, not yet created) will
    read `entries` after the mission completes.
    """

    def __init__(self, events: EventBus):
        self.entries: list[LogEntry] = []
        for et in (
            PersonDetected, WaypointReached, ObstacleBlocked,
            GuidanceReceived, GuidanceApplied, MissionStarted,
            MissionCompleted,
        ):
            events.subscribe(et, self._record)

    def _record(self, event) -> None:
        print(f"[event] {event!r}") # Testing output, remove later. !r ignores formatting like \n

        self.entries.append(LogEntry(
            timestamp=time.perf_counter(),
            event=event,
        ))
