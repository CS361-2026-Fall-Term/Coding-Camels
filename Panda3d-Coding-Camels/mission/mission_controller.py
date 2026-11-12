"""Mission controller — the state machine (KR-06, KR-08, KR-11)."""
from __future__ import annotations

from enum import Enum
import math

from app.config import MISSION_TIME_BUDGET
from app.events import (
    EventBus, PersonDetected, GuidanceReceived, GuidanceApplied,
    MissionStarted, MissionCompleted, CellSweepStarted, 
    CellSweepCompleted, CellSweepAbandoned,
)


_LOG_LABELS = {
    "found": "Person Found",
    "timeout": "Time Limit Reached",
    "exhausted": "All Cells Searched",
}


class MissionState(Enum):
    IDLE = "idle"
    SEARCHING = "searching"
    AWAITING_CONFIRMATION = "awaiting_confirmation"
    COMPLETED = "completed"


class MissionController:
    def __init__(self, events: EventBus, app):
        self.events = events
        self.app = app
        self.state = MissionState.IDLE
        
        self.time_budget = MISSION_TIME_BUDGET
        self.time_elapsed = 0.0
        self.drone_agl = 30.0
        
        self.current_cell = None
        self.sweep_waypoints_remaining = 0
        self._priority_cells: set[tuple[int, int]] = set()

        # Saved state for denying a sighting
        self._interrupted_cell = None
        self._interrupted_remaining = 0
        self._prompt_shown = False
        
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

            is_user_controlling = any(self.app.drone._keys.values())
            if not is_user_controlling and not self.app.drone.has_waypoints() and self.current_cell is None:
                self._enqueue_next_cell_sweep()
                
        elif self.state == MissionState.AWAITING_CONFIRMATION:
            # Once the drone arrives at the hover waypoint, show the prompt.
            if not self.app.drone.has_waypoints() and not self._prompt_shown:
                self.app.sighting_prompt.show()
                self._prompt_shown = True

    def on_waypoint_reached(self) -> None:
        """Called by App.update when a waypoint is popped."""
        if self.state == MissionState.SEARCHING and self.current_cell is not None:
            self.sweep_waypoints_remaining -= 1
            if self.sweep_waypoints_remaining <= 0:
                r, c = self.current_cell
                self.app.probability_map.mark_visited(c, r)
                self._priority_cells.discard((c, r))
                print(f"[Mission] Completed cell sweep for ({r}, {c}). Marked visited.")
                self.app.probability_map.searched_cells_count += 1
                print(f"[Mission] Total searched cells: {self.app.probability_map.searched_cells_count}")
                self.events.emit(CellSweepCompleted(             # <-- new
                    col=c, row=r,
                    bounds=self.app.probability_map.cell_bounds(c, r)))
                self.current_cell = None
                self.app.hud.set_searched_cells_count(self.app.probability_map.searched_cells_count)


    def confirm_sighting(self) -> None:
        """Operator confirmed the person. End the mission successfully."""
        if self.state != MissionState.AWAITING_CONFIRMATION:
            return
            
        self.app.sighting_prompt.hide()
        self._prompt_shown = False
        self._complete("found")

    def deny_sighting(self) -> None:
        """Operator denied the sighting. Resume the interrupted search."""
        if self.state != MissionState.AWAITING_CONFIRMATION:
            return
            
        self.app.sighting_prompt.hide()
        self._prompt_shown = False
        self.state = MissionState.SEARCHING
        self.app.hud.log("Sighting denied. Resuming search.")

        # Restore the interrupted cell sweep
        if self._interrupted_cell is not None:
            self.current_cell = self._interrupted_cell
            r, c = self.current_cell
            sweep_waypoints = self.app.probability_map.get_cell_sweep_waypoints(
                r, c, self.app.world.terrain, self.drone_agl)
            self.sweep_waypoints_remaining = len(sweep_waypoints)
            for wp in sweep_waypoints:
                self.app.drone.enqueue_waypoint(wp)
            self.app._sync_destination_from_queue()
            self.app.waypoint_markers.refresh(self.app.drone.waypoints)
        else:
            # If we were between cells, just grab the next one
            self._enqueue_next_cell_sweep()

    def _complete(self, outcome: str) -> None:
        self.state = MissionState.COMPLETED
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
        if self.state != MissionState.SEARCHING:
            return
            
        self.state = MissionState.AWAITING_CONFIRMATION
        self._prompt_shown = False
        self.app.hud.log("Person detected! Flying to hover position...")
        
        # Save current search progress in case of denial
        self._interrupted_cell = self.current_cell
        self._interrupted_remaining = self.sweep_waypoints_remaining
        
        # Stop the search algorithm
        self.current_cell = None
        self.sweep_waypoints_remaining = 0
        self.app.drone.clear_waypoints()
        
        # Enqueue hover waypoint
        hover_z = event.position.z + self.drone_agl
        hover_wp = (event.position.x, event.position.y, hover_z)
        self.app.drone.enqueue_waypoint(hover_wp)
        self.app._sync_destination_from_queue()
        self.app.waypoint_markers.refresh(self.app.drone.waypoints)

    def _on_guidance_received(self, e: GuidanceReceived) -> None:
        # Don't accept guidance while the mission isn't actively searching.
        # A prompt is up (AWAITING_CONFIRMATION) or the mission is over
        # (COMPLETED) — redirecting the drone would break the current flow.
        if self.state != MissionState.SEARCHING:
            self.app.hud.log(f"Guidance ignored — mission is {self.state.value}")
            return

        min_x, max_x, min_y, max_y = e.bounds
        cells = self.app.probability_map.cells_in_bounds(min_x, max_x, min_y, max_y)
        if not cells:
            self.app.hud.log("Guidance ignored: selection covers no cells")
            return

        if e.kind == "exclude_region":
            self.app.probability_map.zero_cells(cells)
            self._priority_cells.difference_update(cells)   # exclusion wins

            if self.current_cell is not None:
                r, c = self.current_cell
                if (c, r) in cells:
                    self._abandon_current_sweep()
                    self._enqueue_next_cell_sweep()

        elif e.kind == "priority_area":
            self._priority_cells.update(cells)

            # Redirect now, unless we're already sweeping a priority cell.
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
        while self.app.drone.has_waypoints():
            self.app.drone.advance_waypoint()
        if self.current_cell is not None:
            r, c = self.current_cell
            self.events.emit(CellSweepAbandoned(col=c, row=r))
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
        self.events.emit(CellSweepStarted(                       
            col=c, row=r,
            bounds=self.app.probability_map.cell_bounds(c, r)))

        sweep_waypoints = self.app.probability_map.get_cell_sweep_waypoints(
            r, c, self.app.world.terrain, self.drone_agl)
        self.sweep_waypoints_remaining = len(sweep_waypoints)

        for wp in sweep_waypoints:
            self.app.drone.enqueue_waypoint(wp)

        self.app._sync_destination_from_queue()
        self.app.waypoint_markers.refresh(self.app.drone.waypoints)

    def _pick_next_cell(self):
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
