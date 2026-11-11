"""Composition root. The only file that imports across all layers."""
from direct.showbase.ShowBase import ShowBase
from panda3d.core import (
    loadPrcFileData,
    AmbientLight, DirectionalLight,
)

loadPrcFileData("", "model-cache-dir")
loadPrcFileData("", "model-cache-textures #f")

from app.config import (
    CAMERA_OFFSET,
    DEFAULT_SENSOR_FOV,
    FIRST_PERSON_FAR,
    SENSOR_RETURN_SPEED,
    STARTING_POSITION,
    DRONE_SCALE,
    DRONE_ALTITUDE_SPEED,
    DRONE_MOVE_SPEED,
    DRONE_YAW_SPEED,
    WAYPOINT_REACHED_RADIUS,
    DEFAULT_DRONE_AGL,
    DEFAULT_ROUTE_XY,
    PERSON_X_POSITION,
    PERSON_Y_POSITION,
)
from ui.grid_visualizer import GridVisualizer
from mission.probability_map import ProbabilityMap
# Events
from app.events import EventBus, MissionStarted, PersonDetected, GuidanceApplied, GuidanceReceived

from debug.controller import DebugController
from flight.drone import Drone
from mission.mission_log import MissionLog
from sensing.camera_sensor import CameraSensor
from sensing.lidar import LidarController
from ui.hud import HUD
from ui.camera_controller import CameraController
from ui.minimap import Minimap
from ui.speed_and_AGL_input import SpeedAndAGLInput
from ui.waypoint_markers import WaypointMarkers
from world.world import World
from ui.lkp_screen import LKPScreen
from ui.minimap_guidance import MinimapGuidance
from ui.guidance_overlay import GuidanceOverlay


import math


# ----------------------------------------------------------------------
# Runtime state (mutated each frame). Not config.
# ----------------------------------------------------------------------
DESTINATION_POSITION = [0, 0, 0]


class App(ShowBase):
    def __init__(self):
        ShowBase.__init__(self)
        self.lkp_screen = LKPScreen(self, self._launch_simulation)

    def _launch_simulation(self, selection):
        self.map_selection = selection
        self._setup_events()
        self._setup_lights()
        self._setup_world()
        self._setup_minimap()
        self._setup_drone()
        self._setup_camera()
        self._setup_sensing()
        self._setup_obstacles()            # spawns world.obstacles
        self._setup_debug()                # ← after obstacles, so world.obstacles exists
        self._setup_camera_controller()    # ← after debug, so self.debug exists
        self._setup_ui()
        self.taskMgr.add(self.update, "update")
        '''Testing event bus'''
        self.events.emit(MissionStarted(scenario_name="search_mission"))

    # ------------------------------------------------------------------
    # Construction
    # ------------------------------------------------------------------

    def _setup_events(self):
        self.events = EventBus()
        self.mission_log = MissionLog(self.events)
        self._persons_detected: set[int] = set()
        self._priority_cells: set[tuple[int, int]] = set()   # (col, row)

    def _setup_lights(self):
        ambient = AmbientLight("alight")
        ambient.setColor((0.6, 0.6, 0.6, 1))
        self.render.setLight(self.render.attachNewNode(ambient))

        directional = DirectionalLight("dlight")
        directional.setColor((0.4, 0.4, 0.4, 1))
        dlnp = self.render.attachNewNode(directional)
        dlnp.setHpr(0, -60, 0)
        self.render.setLight(dlnp)

        self.setBackgroundColor((0.569, 0.847, 1.0, 1))

    def _setup_world(self):
        self.world = World(
            self.render, self.loader, self.map_selection
        )
        """Initialize mission. Called once at startup."""
        self.probability_map = ProbabilityMap(
            terrain=self.world.terrain,
            last_known_coords=self.map_selection.local_xy,
        )
        # Initialize and draw grid visualizer on terrain
        self.grid_visualizer = GridVisualizer(self.render, self.loader, self.world.terrain)

        # Place person based on the probability grid
        person_x, person_y = self.probability_map.sample_person_position()
        self.world.initialize_person((person_x, person_y))
        print(f"Missing Person placed via probability grid at: ({person_x:.2f}, {person_y:.2f})")

        # Track current cell being searched
        self.current_cell = None
        self.sweep_waypoints_remaining_for_cell = 0

        # self._enqueue_next_cell_sweep()
        # self.droneCamera.lookAt(self.drone.node)


    def _setup_minimap(self):
        self.minimap = Minimap(self, self.world.terrain)
        self.droneCamera = self.camera

    def _setup_drone(self):
        self.drone = Drone(
                self.render,
                STARTING_POSITION,
                scale=DRONE_SCALE,
                move_speed=DRONE_MOVE_SPEED,
                altitude_speed=DRONE_ALTITUDE_SPEED,
                yaw_speed=DRONE_YAW_SPEED,
                )
        # TODO: drone_is_done migrates to MissionController once that exists.
        self.drone.WAYPOINT_THRESHOLD = WAYPOINT_REACHED_RADIUS
        self.drone_is_done = False
        self.navigation_paused = False
        self._drone_agl = DEFAULT_DRONE_AGL

        # Cache drone bounds for ground clamping.
        lower, upper = self.drone.node.getTightBounds(self.render)
        position = self.drone.node.getPos(self.render)
        self.drone_bottom_offset = lower.z - position.z
        half_x = max(abs(lower.x - position.x), abs(upper.x - position.x))
        half_y = max(abs(lower.y - position.y), abs(upper.y - position.y))
        self.drone_ground_radius = math.hypot(half_x, half_y)

        # Spawn at the configured AGL above this tile's actual terrain datum.
        # STARTING_POSITION's old fixed Z was almost 1 km above the lowered
        # OBJ elevations, so the HUD correctly reported that large AGL.
        ground_z = self.world.terrain.get_z(position.x, position.y)
        start_z = ground_z + self._drone_agl - self.drone_bottom_offset
        self.drone.node.setZ(self.render, start_z)
        self.drone.altitude = start_z

        # Clamp to terrain before anything else touches the drone.
        self.world.terrain.clamp_drone(
                self.drone, self.drone_bottom_offset, self.drone_ground_radius,
                self._drone_agl,
                )

    def _setup_camera(self):
        self.camLens.set_near_far(0.1, 50000)
        self.disableMouse()

    def _setup_sensing(self):
        self.lidar = LidarController(self, self.drone.get_speed())
        self.camera_sensor = CameraSensor(
            self,
            fov=DEFAULT_SENSOR_FOV,
            far=FIRST_PERSON_FAR,
            return_speed=SENSOR_RETURN_SPEED,
        )

    def _setup_camera_controller(self):
        self.camera_controller = CameraController(
            base=self,
            drone=self.drone,
            camera_sensor=self.camera_sensor,
            chase_offset=CAMERA_OFFSET,
            debug=self.debug,               # ← new
        )

    def _toggle_debug(self):
        self.debug.toggle()
        self.hud.set_debug_enabled(self.debug.enabled)

    def _setup_debug(self):
        self.debug = DebugController(self.render)
        for obstacle in self.world.obstacles.obstacles:
            self.debug.register_object(obstacle)
        self.debug.register_object(self.world.person.node)
        self.debug.attach_frustum(
            rig_np=self.camera_sensor.detection_rig,
            lens=self.camera_sensor.detection_lens,
        )
        self.debug.register_corridor(self.render, self.lidar)    # ← render, not drone.node
        self.accept("c", self._toggle_debug)

    def _setup_obstacles(self):
        self.world.spawn_obstacles(self, self.drone)
        self.world.terrain.clamp_drone(
                self.drone, self.drone_bottom_offset, self.drone_ground_radius,
                self._drone_agl,
                )

    def _setup_ui(self):
        self.drone.bind_keys(self)
        self.accept("t", self._toggle_navigation)
        self.accept("x", self._toggle_camera_auto_aim)
        self.accept("escape", self.userExit)
        self.hud = HUD(
                base=self,
                drone=self.drone,
                get_terrain_z=self.world.terrain.get_z,
                terrain_clearance=DEFAULT_DRONE_AGL,
                drone_bottom_offset=self.drone_bottom_offset,   # ← new
                )
        self.hud.set_drone_agl(self._drone_agl)          # ← initialize display
        self.speed_and_AGL_input = SpeedAndAGLInput(
                base=self,
                task_mgr=self.taskMgr,
                on_speed_change=self.set_drone_speed,
                on_agl_change=self.set_drone_agl,
                on_error=self._report_operator_error,   # ← new
                )
        self.waypoint_markers = WaypointMarkers(self.render, self.loader)

        self.guidance_overlay = GuidanceOverlay(self.minimap, self.events)
        self.minimap_guidance = MinimapGuidance(self.minimap, self.events)
        self.events.subscribe(GuidanceReceived, self._on_guidance_received)




    # ------------------------------------------------------------------
    # Navigation + Camera state
    # ------------------------------------------------------------------

    def _toggle_camera_auto_aim(self):
        new_state = not self.camera_sensor.auto_aim_enabled
        self.camera_sensor.set_auto_aim(new_state)

        # Stage 3: Log the state to the HUD
        state_str = "ON" if new_state else "OFF"
        self.hud.log(f"Camera auto-follow: {state_str}")
    
    def _toggle_navigation(self):
        self.navigation_paused = not self.navigation_paused
        
        if self.navigation_paused:
            if self.lidar.planner.avoidance_active:
                self.lidar.planner.cancel_avoidance_for_manual()
            self.hud.log("Navigation paused")
        else:
            self.hud.log("Navigation resumed")
        self.hud.set_navigation_paused(self.navigation_paused)

    def set_drone_agl(self, value):
        self._drone_agl = max(0.0, value)
        terrain = self.world.terrain
        clearance = self._center_clearance()
        for wp in self.drone.waypoints:
            new_z = terrain.get_z(wp.x, wp.y) + clearance
            wp.setZ(new_z)
        self._sync_destination_from_queue()
        self.waypoint_markers.refresh(self.drone.waypoints)
        self.hud.set_drone_agl(self._drone_agl)
        self.hud.log(f"AGL set to {self._drone_agl:.1f}")

    def set_drone_speed(self, value):
        """Apply an operator-selected movement speed in the supported range."""
        if not 5.0 <= value <= 20.0:
            self._report_operator_error("Drone speed must be\nbetween 1 and 20.")
            return

        self.drone.MOVE_SPEED = value
        self.lidar.speed = value
        self.lidar.avoidance_speed = value
        self.lidar.navigation.speed = value
        self.lidar.planner.speed = value
        self.lidar.planner.avoidance_speed = value
        self.lidar.manual_stop_distance = max(
            2.5, value * self.lidar.scan_interval * 2.0
        )
        self.lidar.navigation.manual_stop_distance = self.lidar.manual_stop_distance
        self.hud.log(f"Drone speed set to {value:g}.")

    def _center_clearance(self):
        """Convert body-bottom AGL to drone-center clearance for snapping.

        Waypoints store drone-center positions. The operator's AGL refers to
        the body's bottom. The gap between center and bottom is -bottom_offset.
        """
        return self._drone_agl - self.drone_bottom_offset

    # ------------------------------------------------------------------
    # Mission-facing state
    # ------------------------------------------------------------------
    

    def _pick_next_cell(self):
        """Return (row, col) of the next cell to sweep, or None if done."""
        if self._priority_cells:
            p = self.drone.position

            def dist(cell):
                c, r = cell
                x0, x1, y0, y1 = self.probability_map.cell_bounds(c, r)
                return math.hypot((x0 + x1) / 2 - p.x, (y0 + y1) / 2 - p.y)

            c, r = min(self._priority_cells, key=dist)   # nearest first
            return r, c

        r, c = self.probability_map.get_highest_probability_coords()
        if self.probability_map.probability_of(c, r) <= 0.0:
            return None
        return r, c

    def _enqueue_next_cell_sweep(self):
        picked = self._pick_next_cell()
        if picked is None:
            print("[Mission] All cells searched. Search complete!")
            return
        r, c = picked

        self.current_cell = (r, c)
        sweep_waypoints = self.probability_map.get_cell_sweep_waypoints(
            r, c, self.world.terrain, self._drone_agl)
        self.sweep_waypoints_remaining_for_cell = len(sweep_waypoints)

        tag = "PRIORITY " if (c, r) in self._priority_cells else ""
        print(f"[Mission] Routing drone to {tag}cell ({r}, {c}) "
              f"with {len(sweep_waypoints)} sweep waypoints.")

        for wp in sweep_waypoints:
            self.drone.enqueue_waypoint(wp)

        self._sync_destination_from_queue()
        self.waypoint_markers.refresh(self.drone.waypoints)

    def _abandon_current_sweep(self):
        """Drop the in-progress sweep without marking its cell visited."""
        while self.drone.has_waypoints():
            self.drone.advance_waypoint()
        self.current_cell = None
        self.sweep_waypoints_remaining_for_cell = 0

    def _on_guidance_received(self, e: GuidanceReceived):
        min_x, max_x, min_y, max_y = e.bounds
        cells = self.probability_map.cells_in_bounds(min_x, max_x, min_y, max_y)
        if not cells:
            self.hud.log("Guidance ignored: selection covers no cells")
            return

        if e.kind == "exclude_region":
            self.probability_map.zero_cells(cells)
            self._priority_cells.difference_update(cells)   # exclusion wins

            if self.current_cell is not None:
                r, c = self.current_cell
                if (c, r) in cells:
                    self._abandon_current_sweep()
                    self._enqueue_next_cell_sweep()

        elif e.kind == "priority_area":
            self._priority_cells.update(cells)

            # Redirect now, unless we're already sweeping a priority cell.
            if self.current_cell is None:
                redirect = True
            else:
                r, c = self.current_cell
                redirect = (c, r) not in self._priority_cells
            if redirect:
                self._abandon_current_sweep()
                self._enqueue_next_cell_sweep()

        regions = tuple(self.probability_map.cell_bounds(c, r) for c, r in cells)
        self.events.emit(GuidanceApplied(
            kind=e.kind,
            effect_description=f"{len(cells)} cells",
            regions=regions,
        ))
        self.hud.log(f"Guidance applied: {e.kind} ({len(cells)} cells)")


    def _sync_destination_from_queue(self):
        """Push the current destination and queue to the HUD."""
        global DESTINATION_POSITION
        wp = self.drone.current_waypoint
        if wp is not None:
            DESTINATION_POSITION = [wp.x, wp.y, wp.z]
        else:
            p = self.drone.position
            DESTINATION_POSITION = [p.x, p.y, p.z]
        self.hud.set_destination(wp)
        self.hud.set_queue(self.drone.waypoints)


    def raise_current_waypoint(self, target_z):
        """Update the active target after LIDAR finds a building in its way."""
        global DESTINATION_POSITION
        waypoint = self.drone.current_waypoint
        if waypoint is not None:
            waypoint.setZ(target_z)
            DESTINATION_POSITION = [waypoint.x, waypoint.y, waypoint.z]
            self.hud.set_destination(waypoint)
            self.hud.set_queue(self.drone.waypoints)
            self.waypoint_markers.refresh(self.drone.waypoints)
        else:
            DESTINATION_POSITION = [
                DESTINATION_POSITION[0], DESTINATION_POSITION[1], target_z,
            ]
        self.hud.log(f"LIDAR: Raised waypoint to {target_z:.1f} m to clear a building.")
        
    def _load_initial_route(self):
        """Populate the drone's waypoint queue with the default patrol."""
        for x, y in DEFAULT_ROUTE_XY:
            self.drone.enqueue_waypoint(
                self.world.terrain.snapped_waypoint(x, y, self._center_clearance())
            )
        self._sync_destination_from_queue()
        self.waypoint_markers.refresh(self.drone.waypoints)

    def _on_waypoint_submitted(self, x, y):
        waypoint = self.world.terrain.snapped_waypoint(
            x, y, self._center_clearance()
        )
        self.drone.enqueue_waypoint(waypoint)
        self.drone_is_done = False
        self._sync_destination_from_queue()
        self.waypoint_markers.refresh(self.drone.waypoints)
        self.hud.log(
            f"Enqueued waypoint ({x:.0f}, {y:.0f}, +{self._drone_agl:.0f} AGL). "
            f"Queue length {len(self.drone.waypoints)}."
        )

    def _report_operator_error(self, message):
        """Route input errors to the operator HUD so they're visible
        without a console."""
        self.hud.log(f"Input error: {message}")

    # ------------------------------------------------------------------
    # Per frame
    # ------------------------------------------------------------------

    def update(self, task):
        dt = globalClock.getDt()

        previous_position = self.drone.node.getPos(self.render)

        destination = None if self.navigation_paused else DESTINATION_POSITION
        self.lidar.update(dt, destination)
        self.camera_controller.update(dt)

        # Corridor visual: position at drone, aim along last scan direction
        self.debug.update_corridor(
            drone_pos=self.drone.position,
            scan_direction=self.lidar.last_scan_direction,
            obstacle_detected=self.lidar.last_scan_had_obstacle,
        )

        scan = self.camera_sensor.scan(self.world, dt)
        self.debug.on_scan(scan)

        # Emit PersonDetected once per unique person (matching HUD dedup)
        for det in scan.detections:
            if det.object_type != "person":
                continue
            key = id(det.object)
            if key in self._persons_detected:
                continue
            self._persons_detected.add(key)
            self.events.emit(PersonDetected(
                position=det.position,
                distance=det.distance,
                confidence=1.0,   # placeholder until DetectabilityModel exists
            ))

        self.world.terrain.clamp_drone(
                self.drone, self.drone_bottom_offset, self.drone_ground_radius,
                self._drone_agl,
                )
        blocked_obstacle = self.world.constrain_movement(previous_position)
        if blocked_obstacle is not None:
            self.lidar.report_movement_blocked(blocked_obstacle)

        is_user_controlling = any(self.drone._keys.values())

        popped = False
        if (
            not self.navigation_paused
            and not is_user_controlling
            and not self.lidar.avoidance_active
        ):
            while self.drone.has_waypoints() and self.drone.waypoint_reached():
                self.drone.advance_waypoint()
                popped = True
                
                # Track cell waypoint completion
                if self.current_cell is not None:
                    self.sweep_waypoints_remaining_for_cell -= 1
                    if self.sweep_waypoints_remaining_for_cell <= 0:
                        r, c = self.current_cell
                        self.probability_map.mark_visited(c, r)
                        self._priority_cells.discard((c, r))
                        print(f"[Mission] Completed cell sweep for ({r}, {c}). Marked visited (probability set to 0.0).")
                        self.current_cell = None

        if popped:
            self._sync_destination_from_queue()
            self.waypoint_markers.refresh(self.drone.waypoints)
            
            # If current cell sweep finished and drone queue is empty, trigger next cell sweep
            if self.current_cell is None and not self.drone.has_waypoints() and not is_user_controlling:
                self._enqueue_next_cell_sweep()

        if (
            not self.lidar.route_active
            and not self.lidar.avoidance_active
            and not is_user_controlling
        ):
            if not self.drone.has_waypoints():
                self._enqueue_next_cell_sweep()
                if not self.drone.has_waypoints():
                    self.drone_is_done = True

        self.minimap_guidance.tick()
        self.hud.tick(dt, getattr(self.lidar, "last_detections", []))
        return task.cont
