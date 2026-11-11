"""Mission controller — the state machine (KR-06, KR-08, KR-11)."""
from enum import Enum
import math

from app.config import MISSION_TIME_BUDGET
from app.events import (
    EventBus, PersonDetected, GuidanceReceived, GuidanceApplied,
    MissionStarted, MissionCompleted,
)


_LOG_LABELS = {
    "found": "Person Found",
    "timeout": "Time Limit Reached",
    "exhausted": "All Cells Searched",
}


class MissionState(Enum):
    IDLE = "idle"
    SEARCHING = "searching"
    FOUND = "found"
    COMPLETED = "completed"
    REVIEW = "review"


class MissionController:
    """Owns the mission lifecycle and search loop."""

    def __init__(self, events: EventBus, app):
        self.events = events
        self.app = app
        self.state = MissionState.IDLE
        
        # Mission parameters
        self.time_budget = MISSION_TIME_BUDGET
        self.time_elapsed = 0.0
        self.drone_agl = 30.0  # Updated by App when operator changes AGL
        
        # Search state
        self.current_cell = None
        self.sweep_waypoints_remaining = 0
        self._priority_cells: set[tuple[int, int]] = set()
        
        # Subscribe to events
        self.events.subscribe(PersonDetected, self._on_person_detected)
        self.events.subscribe(GuidanceReceived, self._on_guidance_received)

    def start_mission(self) -> None:
        self.state = MissionState.SEARCHING
        self.time_elapsed = 0.0
        self._enqueue_next_cell_sweep()
        self.events.emit(MissionStarted(scenario_name="search_mission"))
        self.app.hud.log("Mission Started. Searching...")

    def tick(self, dt: float) -> None:
        if self.state == MissionState.SEARCHING:
            self.time_elapsed += dt
            if self.time_elapsed >= self.time_budget:
                self._complete("timeout")
                return

            # If the drone has no waypoints and isn't manually controlled, enqueue next cell
            is_user_controlling = any(self.app.drone._keys.values())
            if not is_user_controlling and not self.app.drone.has_waypoints() and self.current_cell is None:
                self._enqueue_next_cell_sweep()
                
        elif self.state == MissionState.FOUND:
            # Wait until the drone reaches the hover waypoint, then complete.
            if not self.app.drone.has_waypoints():
                self._complete("found")

    def on_waypoint_reached(self) -> None:
        """Called by App.update when a waypoint is popped."""
        # Only decrement sweep counters if we are actively searching.
        if self.state == MissionState.SEARCHING and self.current_cell is not None:
            self.sweep_waypoints_remaining -= 1
            if self.sweep_waypoints_remaining <= 0:
                r, c = self.current_cell
                self.app.probability_map.mark_visited(c, r)
                self._priority_cells.discard((c, r))
                print(f"[Mission] Completed cell sweep for ({r}, {c}). Marked visited.")
                self.current_cell = None

    def _complete(self, outcome: str) -> None:
        """End the mission, clear the drone's queue, and show the review UI."""
        self.state = MissionState.COMPLETED

        # Stop the drone immediately — no more waypoint chasing.
        self.app.drone.clear_waypoints()
        self.app._sync_destination_from_queue()

        label = _LOG_LABELS.get(outcome, outcome.capitalize())
        self.events.emit(MissionCompleted(
            outcome=outcome,
            duration=self.time_elapsed,
        ))
        self.app.hud.log(f"Mission ended — {label} ({self.time_elapsed:.1f}s)")

    # ------------------------------------------------------------------
    # EVENT HANDLERS
    # ------------------------------------------------------------------

    def _on_person_detected(self, event: PersonDetected) -> None:
        """Triggered by the camera sensor. Stops search and flies to hover."""
        if self.state != MissionState.SEARCHING:
            return
            
        self.state = MissionState.FOUND
        self.app.hud.log("Person found! Flying to hover position...")
        
        # 1. Stop the search algorithm
        self.current_cell = None
        self.sweep_waypoints_remaining = 0
        
        # 2. Clear the current search queue
        self.app.drone.clear_waypoints()
        
        # 3. Make a waypoint directly above the person
        hover_z = event.position.z + self.drone_agl
        hover_wp = (event.position.x, event.position.y, hover_z)
        
        # 4. Enqueue the hover waypoint
        self.app.drone.enqueue_waypoint(hover_wp)
        self.app._sync_destination_from_queue()
        self.app.waypoint_markers.refresh(self.app.drone.waypoints)

    def _on_guidance_received(self, e: GuidanceReceived) -> None:
        min_x, max_x, min_y, max_y = e.bounds
        cells = self.app.probability_map.cells_in_bounds(min_x, max_x, min_y, max_y)
        if not cells:
            self.app.hud.log("Guidance ignored: selection covers no cells")
            return

        if e.kind == "exclude_region":
            self.app.probability_map.zero_cells(cells)
            self._priority_cells.difference_update(cells)

            if self.current_cell is not None:
                r, c = self.current_cell
                if (c, r) in cells:
                    self._abandon_current_sweep()
                    self._enqueue_next_cell_sweep()

        elif e.kind == "priority_area":
            self._priority_cells.update(cells)

            redirect = True
            if self.current_cell is not None:
                r, c = self.current_cell
                redirect = (c, r) not in self._priority_cells
            
            if redirect:
                self._abandon_current_sweep()
                self._enqueue_next_cell_sweep()

        regions = tuple(self.app.probability_map.cell_bounds(c, r) for c, r in cells)
        self.events.emit(GuidanceApplied(
            kind=e.kind,
            effect_description=f"{len(cells)} cells",
            regions=regions,
        ))
        self.app.hud.log(f"Guidance applied: {e.kind} ({len(cells)} cells)")

    # ------------------------------------------------------------------
    # SWEEP LOGIC
    # ------------------------------------------------------------------

    def _abandon_current_sweep(self) -> None:
        """Drop the in-progress sweep without marking its cell visited."""
        while self.app.drone.has_waypoints():
            self.app.drone.advance_waypoint()
        self.current_cell = None
        self.sweep_waypoints_remaining = 0

    def _enqueue_next_cell_sweep(self) -> None:
        picked = self._pick_next_cell()
        if picked is None:
            self.app.hud.log("All cells searched. Search complete.")
            self._complete("exhausted")
            return
        r, c = picked

        self.current_cell = (r, c)
        sweep_waypoints = self.app.probability_map.get_cell_sweep_waypoints(
            r, c, self.app.world.terrain, self.drone_agl)
        self.sweep_waypoints_remaining = len(sweep_waypoints)

        tag = "PRIORITY " if (c, r) in self._priority_cells else ""
        print(f"[Mission] Routing drone to {tag}cell ({r}, {c}) with {len(sweep_waypoints)} waypoints.")

        for wp in sweep_waypoints:
            self.app.drone.enqueue_waypoint(wp)

        self.app._sync_destination_from_queue()
        self.app.waypoint_markers.refresh(self.app.drone.waypoints)

    def _pick_next_cell(self) -> tuple[int, int] | None:
        """Return (row, col) of the next cell to sweep, or None if done."""
        if self._priority_cells:
            p = self.app.drone.position
            def dist(cell):
                c, r = cell
                x0, x1, y0, y1 = self.app.probability_map.cell_bounds(c, r)
                return math.hypot((x0 + x1) / 2 - p.x, (y0 + y1) / 2 - p.y)
            c, r = min(self._priority_cells, key=dist)
            return r, c

        r, c = self.app.probability_map.get_highest_probability_coords()
        if self.app.probability_map.probability_of(c, r) <= 0.0:
            return None
        return r, c
