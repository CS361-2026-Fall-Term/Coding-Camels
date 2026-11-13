"""Event bus and event dataclasses. Imports no game code.

Events describe past-tense facts ("person was detected", "waypoint was
reached"). Payloads are frozen dataclasses with value types only —
Point3, float, str, tuple. No NodePaths, no mutable objects. See
docs/event-bus.md for the reasoning.

The bus is synchronous: emit() calls every subscriber in registration
order, on the same thread, with no return value. Adding a subscriber
does not require editing the emitter.
"""
from dataclasses import dataclass
from collections import defaultdict
from panda3d.core import Point3


# ----------------------------------------------------------------------
# Event types
# ----------------------------------------------------------------------
# All events are frozen — broadcast to multiple consumers, must not
# diverge between them.

@dataclass(frozen=True)
class PersonDetected:
    """A person detection was confirmed by the detectability model."""
    position: Point3
    distance: float
    confidence: float


@dataclass(frozen=True)
class WaypointReached:
    """The drone arrived at its current waypoint."""
    waypoint: Point3


@dataclass(frozen=True)
class ObstacleBlocked:
    """The drone's path was physically blocked by an obstacle."""
    position: Point3


@dataclass(frozen=True)
class GuidanceReceived:
    """Operator submitted guidance (priority area, exclude region, sighting)."""
    kind: str          # "priority_area" | "exclude_region" | "sighting"
    bounds: tuple      # (min_x, max_x, min_y, max_y)
    note: str = ""


@dataclass(frozen=True)
class GuidanceApplied:
    """The mission acknowledged and applied the operator's guidance."""
    kind: str
    effect_description: str


@dataclass(frozen=True)
class MissionStarted:
    """A mission began."""
    scenario_name: str = ""


@dataclass(frozen=True)
class MissionCompleted:
    """A mission ended (found, timeout, or aborted)."""
    outcome: str       # "found" | "timeout" | "aborted"
    duration: float

@dataclass(frozen=True)
class GuidanceApplied:
    """The mission acknowledged and applied the operator's guidance."""
    kind: str
    effect_description: str
    regions: tuple = ()    # one (min_x, max_x, min_y, max_y) per affected cell

@dataclass(frozen=True)
class CellSweepStarted:
    """The drone began sweeping a grid cell."""
    col: int
    row: int
    bounds: tuple      # (min_x, max_x, min_y, max_y)

@dataclass(frozen=True)
class GuidanceCleared:
    """The operator cleared all minimap guidance."""

@dataclass(frozen=True)
class CellSweepCompleted:
    """The drone finished sweeping a grid cell."""
    col: int
    row: int
    bounds: tuple


@dataclass(frozen=True)
class CellSweepAbandoned:
    """A sweep was dropped before finishing (priority redirect or exclusion)."""
    col: int
    row: int


# ----------------------------------------------------------------------
# The bus
# ----------------------------------------------------------------------

class EventBus:
    """Synchronous type-keyed pub/sub. ~15 lines of logic."""

    def __init__(self):
        self._subscribers = defaultdict(list)

    def subscribe(self, event_type, callback):
        """Register callback to be invoked when event_type is emitted."""
        self._subscribers[event_type].append(callback)

    def emit(self, event):
        """Notify every subscriber of type(event), in registration order."""
        for callback in self._subscribers[type(event)]:
            callback(event)
