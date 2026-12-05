"""Composition root. The only file that imports across all layers."""
from direct.showbase.ShowBase import ShowBase
from panda3d.core import (
    loadPrcFileData,
    AmbientLight, DirectionalLight, BitMask32,
)

loadPrcFileData("", "model-cache-dir")
loadPrcFileData("", "model-cache-textures #f")
loadPrcFileData("", "assimp-remove-redundant-materials #f")

from app.config import (
    CAMERA_OFFSET,
    DEFAULT_SENSOR_FOV,
    DEFAULT_SENSOR_PITCH,
    FIRST_PERSON_FAR,
    SENSOR_RETURN_SPEED,
    STARTING_POSITION,
    DRONE_SCALE,
    DRONE_ALTITUDE_SPEED,
    DRONE_MOVE_SPEED,
    DRONE_YAW_SPEED,
    WAYPOINT_REACHED_RADIUS,
    MIN_OPERATOR_AGL,
    MAX_OPERATOR_AGL,
    DEFAULT_DRONE_AGL,
    DEFAULT_ROUTE_XY,
    PERSON_X_POSITION,
    PERSON_Y_POSITION,
    SENSOR_RANGE,
    RAIN_SENSOR_RANGE_FACTOR,
)
from ui.grid_visualizer import GridVisualizer
from mission.probability_map import ProbabilityMap
from ui.heatmap_visualizer import HeatmapVisualizer

# Events
from app.events import (EventBus, MissionStarted, PersonDetected,
    TreeOverflightRequired,
    GuidanceReceived, GuidanceApplied, GuidanceCleared,
    CellSweepStarted, CellCleared, CellSweepAbandoned, 
    )

from debug.controller import DebugController
from world.world import World
from flight.drone import Drone
from mission.mission_log import MissionLog
from mission.mission_controller import MissionController, MissionState
from sensing.camera_sensor import CameraSensor
from sensing.lidar import LidarController
from ui.hud import HUD
from ui.camera_controller import CameraController
from ui.rain_effect import RainEffect
from ui.minimap import Minimap
from ui.speed_and_AGL_input import SpeedAndAGLInput
from ui.waypoint_markers import WaypointMarkers
from ui.review_view import ReviewView
from ui.sighting_prompt import SightingPrompt
from ui.lkp_screen import LKPScreen
from ui.minimap_guidance import MinimapGuidance
from ui.guidance_overlay import GuidanceOverlay
from ui.search_progress_overlay import SearchProgressOverlay
from ui.tutorial_overlay import TutorialOverlay


import math


# ----------------------------------------------------------------------
# Runtime state (mutated each frame). Not config.
# ----------------------------------------------------------------------
DESTINATION_POSITION = [0, 0, 0]
MAIN_CAMERA_MASK = BitMask32.bit(0)
MINIMAP_CAMERA_MASK = BitMask32.bit(1)
HEATMAP_CAMERA_MASK = BitMask32.bit(2)

class App(ShowBase):
    def __init__(self):
        ShowBase.__init__(self)
        self.lkp_screen = LKPScreen(self, self._launch_simulation)

    def _launch_simulation(self, selection, age, mobility_score, show_tutorial=False, is_raining=False, battery_duration=600.0):
        self.simulation_started = False
        self.map_selection = selection
        self.person_age = age
        self.person_mobility_score = mobility_score
        self._setup_events()
        self._setup_lights()
        self._setup_world()
        self._setup_minimap()
        self._setup_drone()
        self._setup_camera()
        self._setup_sensing()
        self._setup_debug()
        self._setup_camera_controller()    # ← after debug, so self.debug exists
        self.mission = MissionController(self.events, self, time_budget=battery_duration)
        self.person_mobility_score = mobility_score
        self.show_tutorial = show_tutorial
        self.is_raining = is_raining
        self._setup_ui()
        
        # Apply initial rain state to sensors and visual effects
        self._set_raining(self.is_raining)

        self.taskMgr.add(self.update, "update")
        if self.tutorial is None:
            self._begin_mission()
        

    # ------------------------------------------------------------------
    # Construction
    # ------------------------------------------------------------------

    def _setup_events(self):
        self.events = EventBus()
        self.events.subscribe(
            TreeOverflightRequired, self._on_tree_overflight_required
        )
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
            age=self.person_age,
            mobility_score=self.person_mobility_score,
        )
        print("LKP local XY:", self.probability_map.lkp_x, self.probability_map.lkp_y)
        # Initialize and draw grid visualizer on terrain
        self.grid_visualizer = GridVisualizer(self.render, self.loader, self.world.terrain)
        self.grid_visualizer.root_node.hide(MAIN_CAMERA_MASK)
        # Initialize heatmap visualizer visible exclusively in the heatmap window
        self.heatmap_visualizer = HeatmapVisualizer(
            self.render, self.world.terrain, self.probability_map, HEATMAP_CAMERA_MASK
        )
        # Place person based on the probability grid
        person_x, person_y = self.probability_map.sample_person_position()
        self.world.initialize_person(
            (person_x, person_y), self.probability_map.sample_person_position,
        )
        print(f"Missing Person placed via probability grid at: ({person_x:.2f}, {person_y:.2f})")

    def _setup_minimap(self):
        self.minimap = Minimap(self, self.world.terrain, title="Minimap", origin=(50, 100))
        self.cam.node().setCameraMask(MAIN_CAMERA_MASK)
        self.minimap.camera.node().setCameraMask(MINIMAP_CAMERA_MASK)
        self.heatmap = Minimap(self, self.world.terrain, title="Heatmap", origin=(900, 100))
        self.heatmap.camera.node().setCameraMask(HEATMAP_CAMERA_MASK)
        self.heatmap.add_heatmap_legend()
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
        self._temporary_tree_clearance_z = None
        self._temporary_agl_waypoint = None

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
        self.minimap.create_drone_marker(MAIN_CAMERA_MASK)
        self.minimap.update_drone_marker(self.drone)

    def _setup_camera(self):
        self.camLens.set_near_far(0.1, 50000)
        self.disableMouse()

    def _setup_sensing(self):
        self.lidar = LidarController(self, self.drone.get_speed())
        self.camera_sensor = CameraSensor(
            self,
            fov=DEFAULT_SENSOR_FOV,
            pitch=DEFAULT_SENSOR_PITCH,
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
            terrain=self.world.terrain,
        )

    def _toggle_debug(self):
        self.debug.toggle()
        self.waypoint_markers.set_visible(self.debug.enabled)
        self.hud.set_debug_enabled(self.debug.enabled)

    def _setup_debug(self):
        self.debug = DebugController(self.render)
        self.debug.register_object(self.world.person.node)
        self.debug.attach_person_marker(self.world.person.node, MAIN_CAMERA_MASK)
        self.debug.attach_frustum(
            rig_np=self.camera_sensor.detection_rig,
            lens=self.camera_sensor.detection_lens,
        )
        self.debug.register_corridor(self.render, self.lidar)    # ← render, not drone.node
        self.accept("c", self._toggle_debug)

    def _setup_ui(self):
        self.drone.bind_keys(self)
        self.accept("t", self._toggle_navigation)
        self.accept("x", self._toggle_camera_auto_aim)
        self.accept("i", self._report_weather)
        self.accept("escape", self.userExit)
        self.hud = HUD(
                base=self,
                drone=self.drone,
                get_terrain_z=self.world.terrain.get_z,
                terrain_clearance=DEFAULT_DRONE_AGL,
                drone_bottom_offset=self.drone_bottom_offset,   # ← new
                )
    
        self.rain_effect = RainEffect(self)

        self.hud.set_drone_agl(self._drone_agl)
        self.hud.set_weather_status(self.is_raining)
        self._toggle_rain
        self.speed_and_AGL_input = SpeedAndAGLInput(
                base=self,
                task_mgr=self.taskMgr,
                on_speed_change=self.set_drone_speed,
                on_agl_change=self.set_drone_agl,
                on_error=self._report_operator_error,   # ← new
                )
        self.waypoint_markers = WaypointMarkers(self.render, self.loader)

        self.search_progress = SearchProgressOverlay(self.minimap, self.events)
        self.guidance_overlay = GuidanceOverlay(self.minimap, self.events)
        self.minimap_guidance = MinimapGuidance(self.minimap, self.events)
        self.review_view = ReviewView(
                events=self.events, 
                on_restart=self._restart_simulation,
                mission_log=self.mission_log, # Add this
                )
        self.sighting_prompt = SightingPrompt(
            on_confirm=self.mission.confirm_sighting,
        )

        self.tutorial = (
            TutorialOverlay(self, on_close=self._begin_mission)
            if self.show_tutorial else None
        )

    def _restart_simulation(self):
        # For now, exiting the app is the cleanest way to fully reset state.
        # In the future, you can implement a proper teardown() and re-run _launch_simulation().
        self.userExit()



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

    def _toggle_rain(self):
        """Toggle rain and update sensor detection ranges."""
        self._set_raining(not self.is_raining)

    def _report_weather(self):
        """Report the current weather status to the operator."""
        if self.is_raining:
            self.hud.log("Weather report: It is raining.")
        else:
            self.hud.log("Weather report: It is not raining.")

    def _set_raining(self, is_raining):
        """Apply weather conditions to both sensors."""
        self.is_raining = is_raining

        if self.is_raining:
            sensor_range = SENSOR_RANGE * RAIN_SENSOR_RANGE_FACTOR
            self.hud.log("Weather changed: RAINING")
        else:
            sensor_range = SENSOR_RANGE
            self.hud.log("Weather changed: CLEAR")

        self.lidar.set_detection_range(sensor_range)
        self.camera_sensor.set_raining(self.is_raining)
        self.rain_effect.set_raining(self.is_raining)
        self.hud.set_weather_status(self.is_raining)

    def set_drone_agl(self, value):
        if value < MIN_OPERATOR_AGL:
            self._report_operator_error(
                f"AGL must be at least {MIN_OPERATOR_AGL}"
            )
            return
        if value > MAX_OPERATOR_AGL:
            self._report_operator_error(
                f"AGL must be at most {MAX_OPERATOR_AGL}"
            )
            return

        self._drone_agl = value
        self.mission.drone_agl = self._drone_agl

        terrain = self.world.terrain
        clearance = self._center_clearance()
        for wp in self.drone.waypoints:
            new_z = terrain.get_z(wp.x, wp.y) + clearance
            wp.setZ(new_z)

        self._sync_destination_from_queue()
        self.waypoint_markers.refresh(self.drone.waypoints)
        self.hud.set_drone_agl(self._effective_agl())
        self.hud.log(f"AGL set to {self._drone_agl:.1f}")

    def set_drone_speed(self, value):
        """Apply an operator-selected movement speed in the supported range."""
        if not 5.0 <= value <= 50.0:
            self._report_operator_error("Drone speed must be\nbetween 5 and 50.")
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

    def _effective_agl(self, ground_z=None):
        agl = self._drone_agl
        if self._temporary_tree_clearance_z is not None:
            if ground_z is None:
                ground_z = self.world.terrain.get_z(
                    self.drone.position.x, self.drone.position.y,
                )
            agl = max(
                agl,
                self._temporary_tree_clearance_z
                - ground_z
                + self.drone_bottom_offset,
            )
        return agl

    def _active_center_clearance(self, ground_z=None):
        return self._effective_agl(ground_z) - self.drone_bottom_offset

    def begin_temporary_tree_overflight(self, minimum_center_z):
        """Raise the active waypoint's AGL until that waypoint is reached."""
        waypoint = self.drone.current_waypoint
        if waypoint is None:
            return False

        ground_z = self.world.terrain.get_z(
            self.drone.position.x, self.drone.position.y,
        )
        previous_agl = self._effective_agl()
        if self._temporary_agl_waypoint is not waypoint:
            self._temporary_agl_waypoint = waypoint
            self._temporary_tree_clearance_z = minimum_center_z
        else:
            self._temporary_tree_clearance_z = max(
                self._temporary_tree_clearance_z, minimum_center_z,
            )

        target_z = ground_z + self._active_center_clearance(ground_z)
        waypoint.setZ(max(waypoint.z, target_z))
        self._sync_destination_from_queue()
        self.waypoint_markers.refresh(self.drone.waypoints)
        effective_agl = self._effective_agl(ground_z)
        self.hud.set_drone_agl(effective_agl)
        if effective_agl > previous_agl + 0.05:
            self.hud.log(
                "LIDAR: Temporarily raising AGL to "
                f"{effective_agl:.1f} m to clear a tree."
            )
        return True

    def _on_tree_overflight_required(self, event):
        self.begin_temporary_tree_overflight(event.minimum_center_z)

    def _clear_temporary_tree_overflight(self):
        was_active = self._temporary_tree_clearance_z is not None
        self._temporary_tree_clearance_z = None
        self._temporary_agl_waypoint = None
        self.hud.set_drone_agl(self._drone_agl)
        if was_active:
            self.hud.log(
                f"LIDAR: Restored AGL to {self._drone_agl:.1f} m."
            )

    def _clear_stale_temporary_tree_overflight(self):
        if (
            self._temporary_agl_waypoint is not None
            and self._temporary_agl_waypoint is not self.drone.current_waypoint
        ):
            self._clear_temporary_tree_overflight()

    # ------------------------------------------------------------------
    # Mission-facing state
    # ------------------------------------------------------------------

    def _begin_mission(self):
        if self.simulation_started:
            return
        self.simulation_started = True
        self.mission.start_mission()

    def _sync_destination_from_queue(self):
        """Push the current waypoint Z and the current cell to the HUD."""
        global DESTINATION_POSITION
        wp = self.drone.current_waypoint
        if wp is not None:
            DESTINATION_POSITION = [wp.x, wp.y, wp.z]
        else:
            p = self.drone.position
            DESTINATION_POSITION = [p.x, p.y, p.z]
        self.hud.set_cell_target(self.mission.current_cell)


    def raise_current_waypoint(self, target_z):
        """Update the active target after LIDAR finds a building in its way."""
        global DESTINATION_POSITION
        waypoint = self.drone.current_waypoint
        if waypoint is not None:
            waypoint.setZ(target_z)
            self._sync_destination_from_queue()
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
        if not self.simulation_started:
            return task.cont
        dt = globalClock.getDt()

        # 1. Tick the mission (handles timeouts and new cell sweeps)
        self.mission.tick(dt)
        self._clear_stale_temporary_tree_overflight()
        # Battery = fraction of the mission time budget still remaining.
        # Clamped because dt can overshoot the budget by one frame.
        remaining = 1.0 - (self.mission.time_elapsed / self.mission.time_budget)
        self.hud.set_battery(remaining * 100.0)
        self.hud.set_remaining_area(self.probability_map.remaining_cells_percent())

        # 1b. Continuous terrain following. While searching autonomously,
        # retarget the current waypoint's Z to (terrain under the drone + AGL).
        # As the drone flies toward the waypoint's X,Y, its target Z tracks any
        # incline or decline it crosses, so it climbs the hill instead of
        # clipping into it. Skipped during manual flight, pause, and
        # AWAITING_CONFIRMATION (where the drone must hold its hover position).
        is_user_controlling = any(self.drone._keys.values())
        if (
            not is_user_controlling
            and not self.navigation_paused
            and self.mission.state == MissionState.SEARCHING
            and self.drone.has_waypoints()
        ):
            wp = self.drone.current_waypoint
            ground_z = self.world.terrain.get_z(
                self.drone.position.x, self.drone.position.y,
            )
            target_z = ground_z + self._active_center_clearance(ground_z)
            if abs(wp.z - target_z) > 0.05:
                wp.setZ(target_z)
                DESTINATION_POSITION[2] = target_z

        # 2. Run navigation and sensing
        destination = None if self.navigation_paused else DESTINATION_POSITION
        self.lidar.update(dt, destination)
        self.camera_controller.update(dt)
        self.rain_effect.update(dt)

        self.debug.update_corridor(
            drone_pos=self.drone.position,
            scan_direction=self.lidar.last_scan_direction,
            obstacle_detected=self.lidar.last_scan_had_obstacle,
        )

        scan = self.camera_sensor.scan(self.world, dt)
        self.debug.on_scan(scan)

        for det in scan.detections:
            if det.object_type != "person":
                continue
            key = id(det.object)
            if key in self._persons_detected:
                continue
            self._persons_detected.add(key)
            self.hud.set_detection_distance(det.distance)
            self.events.emit(PersonDetected(
                position=det.position,
                distance=det.distance,
                confidence=1.0,
            ))

        # Physical safety floor only — AGL is enforced by waypoint Z tracking
        # above, not by a hard clamp here. Using 0.05 instead of _drone_agl
        # fixes the "drone hovers above waypoints" bug: the hard clamp is now
        # 25× lower than waypoint Z, so it can never push the drone past a
        # target.
        self.world.terrain.clamp_drone(
            self.drone, self.drone_bottom_offset, self.drone_ground_radius,
            0.05,
        )
        popped = False
        if (
            not self.navigation_paused
            and not is_user_controlling
            and not self.lidar.avoidance_active
            and self.mission.state in (MissionState.SEARCHING, MissionState.AWAITING_CONFIRMATION)
        ):
            while self.drone.has_waypoints() and self.drone.waypoint_reached():
                completed_tree_overflight = (
                    self._temporary_agl_waypoint is self.drone.current_waypoint
                )
                self.drone.advance_waypoint()
                if completed_tree_overflight:
                    self._clear_temporary_tree_overflight()
                popped = True
                self.mission.on_waypoint_reached()
                if completed_tree_overflight:
                    break

        if popped:
            self._sync_destination_from_queue()
            self.waypoint_markers.refresh(self.drone.waypoints)

        self.minimap.update_drone_marker(self.drone)
        self.heatmap_visualizer.update()
        self.minimap_guidance.tick()
        self.hud.tick(dt, getattr(self.lidar, "last_detections", []))
        return task.cont
