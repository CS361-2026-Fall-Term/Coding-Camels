"""Mission log — records events for KR-11 post-mission review."""
import time
from dataclasses import dataclass

from app.events import (
    EventBus, PersonDetected, WaypointReached, ObstacleBlocked,
    GuidanceReceived, GuidanceApplied, MissionStarted, MissionCompleted,
)


@dataclass
class LogEntry:
    timestamp: float    # wall-clock epoch seconds from time.time()
    event: object


class MissionLog:
    def __init__(self, events: EventBus):
        self.entries: list[LogEntry] = []
        for et in (
            PersonDetected, WaypointReached, ObstacleBlocked,
            GuidanceReceived, GuidanceApplied, MissionStarted,
            MissionCompleted,
        ):
            events.subscribe(et, self._record)

    def _record(self, event) -> None:
        self.entries.append(LogEntry(timestamp=time.time(), event=event))
        print(f"[{time.strftime('%H:%M:%S')}] {type(event).__name__}")

    def get_formatted_entries(self) -> list[str]:
        """Return the log as a list of human-readable strings for the UI."""
        formatted = []
        for entry in self.entries:
            # Convert epoch seconds to local time, format as HH:MM:SS
            t = time.strftime("%H:%M:%S", time.localtime(entry.timestamp))
            name = type(entry.event).__name__

            if isinstance(entry.event, WaypointReached):
                details = f"({entry.event.waypoint.x:.0f}, {entry.event.waypoint.y:.0f})"
            elif isinstance(entry.event, GuidanceApplied):
                details = f"{entry.event.kind} ({entry.event.effect_description})"
            elif isinstance(entry.event, MissionCompleted):
                details = f"Outcome: {entry.event.outcome}"
            else:
                details = ""

            formatted.append(f"[{t}] {name} {details}".strip())
        return formatted
