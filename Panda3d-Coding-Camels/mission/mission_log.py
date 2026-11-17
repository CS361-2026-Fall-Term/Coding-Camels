"""Mission log — records events for KR-11 post-mission review."""
import time
from dataclasses import dataclass

from app.events import (
    EventBus, PersonDetected, CellCleared, ObstacleBlocked,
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
            PersonDetected, CellCleared, ObstacleBlocked,
            GuidanceReceived, GuidanceApplied, MissionStarted,
            MissionCompleted,
        ):
            events.subscribe(et, self._record)

    def _record(self, event) -> None:
        self.entries.append(LogEntry(timestamp=time.time(), event=event))
        name = type(event).__name__
        details = self._format_details(event)
        print(f"[{time.strftime('%H:%M:%S')}] {name} {details}".strip())

    def _format_details(self, event) -> str:
        """Human-readable details for the known event types. Shared by the
        console debug print and the review screen formatter."""
        if isinstance(event, CellCleared):
            return f"({event.col}, {event.row})"
        if isinstance(event, GuidanceApplied):
            return f"{event.kind} ({event.effect_description})"
        if isinstance(event, MissionCompleted):
            return f"Outcome: {event.outcome}"
        return ""

    def get_formatted_entries(self) -> list[str]:
        formatted = []
        for entry in self.entries:
            t = time.strftime("%H:%M:%S", time.localtime(entry.timestamp))
            name = type(entry.event).__name__
            details = self._format_details(entry.event)
            formatted.append(f"[{t}] {name} {details}".strip())
        return formatted
