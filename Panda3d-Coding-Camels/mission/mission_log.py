"""Mission log — records events for KR-11 post-mission review."""
import time
from dataclasses import dataclass

from app.events import (
    EventBus, PersonDetected, WaypointReached, ObstacleBlocked,
    GuidanceReceived, GuidanceApplied, MissionStarted, MissionCompleted,
)

@dataclass
class LogEntry:
    timestamp: float
    event: object

class MissionLog:
    def __init__(self, events: EventBus):
        self.entries: list[LogEntry] = []
        self._start_time = None
        for et in (
            PersonDetected, WaypointReached, ObstacleBlocked,
            GuidanceReceived, GuidanceApplied, MissionStarted,
            MissionCompleted,
        ):
            events.subscribe(et, self._record)

    def _record(self, event) -> None:
        now = time.perf_counter()
        
        # Start the timer on the first event
        if self._start_time is None:
            self._start_time = now
            
        rel_time = now - self._start_time
        self.entries.append(LogEntry(timestamp=rel_time, event=event))
        
        # Keep console output for debugging
        print(f"[{rel_time:5.1f}s] {type(event).__name__}")

    def get_formatted_entries(self) -> list[str]:
        """Return the log as a list of human-readable strings for the UI."""
        formatted = []
        for entry in self.entries:
            t = f"[{entry.timestamp:5.1f}s]"
            name = type(entry.event).__name__
            
            # Add specific details based on the event type
            if isinstance(entry.event, WaypointReached):
                details = f"({entry.event.waypoint.x:.0f}, {entry.event.waypoint.y:.0f})"
            elif isinstance(entry.event, GuidanceApplied):
                details = f"{entry.event.kind} ({entry.event.effect_description})"
            elif isinstance(entry.event, MissionCompleted):
                details = f"Outcome: {entry.event.outcome}"
            else:
                details = ""
                
            formatted.append(f"{t} {name} {details}".strip())
        return formatted
