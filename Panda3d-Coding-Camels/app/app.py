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
    STARTING_POSITION,
    DRONE_SCALE,
    TERRAIN_CLEARANCE,
    PERSON_X_POSITION,
    PERSON_Y_POSITION,
)
from ui.grid_visualizer import GridVisualizer
from mission.probability_map import ProbabilityMap
from app.events import EventBus, MissionStarted
from flight.drone import Drone
from mission.mission_log import MissionLog
from sensing.lidar import LidarController
from ui.hud import HUD
from ui.lidar_corridor_visual import LidarCorridorVisual
from ui.minimap import Minimap
from ui.person_cone_visual import PersonConeVisual
from ui.waypoint_entry import WaypointEntry
from ui.waypoint_markers import WaypointMarkers
from world.world import World

import math


# ----------------------------------------------------------------------
# Runtime state (mutated each frame). Not config.
# ----------------------------------------------------------------------
DESTINATION_POSITION = [0, 0, 0]


class App(ShowBase):
    def __init__(self):
        ShowBase.__init__(self)
        self._setup_events()
        self._setup_lights()
        self._setup_world()
        self._setup_minimap()
        self._setup_drone()
        self._setup_camera()
        self._setup_sensing()
        self._setup_obstacles()
        self._setup_ui()
        self._setup_initial_route()
        self._setup_mission()
        self.taskMgr.add(self.update, "update")

        '''Testing event bus'''
        self.events.emit(MissionStarted(scenario_name="search_mission"))

    # ------------------------------------------------------------------
    # Construction
    # ------------------------------------------------------------------

    def _setup_events(self):
        self.events = EventBus()
        self.mission_log = MissionLog(self.events)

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
            self.render, self.loader,
            (PERSON_X_POSITION, PERSON_Y_POSITION),
        )

    def _setup_minimap(self):
        self.minimap = Minimap(self)
        self.droneCamera = self.camera

    def _setup_drone(self):
        self.drone = Drone(self.render, STARTING_POSITION, scale=DRONE_SCALE)
        # TODO: drone_is_done migrates to MissionController once that exists.
        self.drone_is_done = False

        # Cache drone bounds for ground clamping.
        lower, upper = self.drone.node.getTightBounds(self.render)
        position = self.drone.node.getPos(self.render)
        self.drone_bottom_offset = lower.z - position.z
        half_x = max(abs(lower.x - position.x), abs(upper.x - position.x))
        half_y = max(abs(lower.y - position.y), abs(upper.y - position.y))
        self.drone_ground_radius = math.hypot(half_x, half_y)

        # Clamp to terrain before anything else touches the drone.
        self.world.terrain.clamp_drone(
            self.drone, self.drone_bottom_offset, self.drone_ground_radius
        )

    def _setup_camera(self):
        self.camLens.set_fov(90)
        self.camLens.set_near_far(0.1, 50000)
        self.disableMouse()
        self.camera.reparentTo(self.drone.node)
        self.camera.set_pos(*CAMERA_OFFSET)
        self.camera.lookAt(self.drone.node)

    def _setup_sensing(self):
        self.lidar = LidarController(self, self.drone.get_speed())
        self.lidar.lidar_visual = LidarCorridorVisual(
            render=self.render,
            scan_range=self.lidar.range,
            width=self.lidar.width,
            height=self.lidar.height,
            scan_interval=self.lidar.scan_interval,
        )
        self.lidar.person_cone_visual = PersonConeVisual(
            render=self.render,
            base_range=self.lidar.range,
        )

    def _setup_obstacles(self):
        self.world.spawn_obstacles(self, self.drone)
        self.world.terrain.clamp_drone(
            self.drone, self.drone_bottom_offset, self.drone_ground_radius
        )

    def _setup_ui(self):
        self.drone.bind_keys(self)
        self.hud = HUD(
            base=self,
            drone=self.drone,
            get_terrain_z=self.world.terrain.get_z,
            terrain_clearance=TERRAIN_CLEARANCE,
        )
        self.waypoint_entry = WaypointEntry(
            base=self,
            task_mgr=self.taskMgr,
            on_submit=self._on_waypoint_submitted,
        )
        self.waypoint_markers = WaypointMarkers(self.render, self.loader)

    def _setup_initial_route(self):
    # We initialize probability map here or in _setup_mission so it's available
        pass

    # ------------------------------------------------------------------
    # Mission-facing state
    # ------------------------------------------------------------------
    def _setup_mission(self):
        """Initialize mission. Called once at startup."""
        self.probability_map = ProbabilityMap(
            terrain=self.world.terrain,
            last_known_coords=(0.0, 0.0)
        )
        # Initialize and draw grid visualizer on terrain
        self.grid_visualizer = GridVisualizer(self.render, self.loader, self.world.terrain)

        # Place person based on the probability grid
        person_x, person_y = self.probability_map.sample_person_position()
        if hasattr(self.world, 'person') and self.world.person:
            # Reposition person node on terrain
            z = self.world.terrain.get_z(person_x, person_y) + 5.0
            self.world.person.node.setPos(person_x, person_y, z)
        print(f"Missing Person placed via probability grid at: ({person_x:.2f}, {person_y:.2f})")

        # Track current cell being searched
        self.current_cell = None
        self.sweep_waypoints_remaining_for_cell = 0

        self._enqueue_next_cell_sweep()
        self.droneCamera.lookAt(self.drone.node)

    def _enqueue_next_cell_sweep(self):
        """Finds the highest probability cell, generates its sweep waypoints, enqueues them, and sets up cell tracking."""
        r, c = self.probability_map.get_highest_probability_coords()
        
        # Check if max probability is essentially 0 or grid is fully searched
        if self.probability_map.probability_of(c, r) <= 0.0:
            print("[Mission] All cells searched or maximum probability is zero. Search complete!")
            return

        self.current_cell = (r, c)
        sweep_waypoints = self.probability_map.get_cell_sweep_waypoints(r, c, self.world.terrain, TERRAIN_CLEARANCE)
        self.sweep_waypoints_remaining_for_cell = len(sweep_waypoints)
        
        print(f"[Mission] Routing drone to search highest probability cell ({r}, {c}) with {len(sweep_waypoints)} sweep waypoints.")
        
        for wp in sweep_waypoints:
            self.drone.enqueue_waypoint(wp)
            
        self._sync_destination_from_queue()
        self.waypoint_markers.refresh(self.drone.waypoints)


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

    def _load_initial_route(self):
        """Populate the drone's waypoint queue with a starting patrol."""
        route = [
            (50, 50), (50, -50), (-50, -50), (-50, 50),
            (PERSON_X_POSITION, PERSON_Y_POSITION),
        ]
        for x, y in route:
            self.drone.enqueue_waypoint(
                self.world.terrain.snapped_waypoint(x, y, TERRAIN_CLEARANCE)
            )
        self._sync_destination_from_queue()
        self.waypoint_markers.refresh(self.drone.waypoints)

    def _on_waypoint_submitted(self, x, y, z):
        """Handle a validated waypoint submission from WaypointEntry."""
        waypoint = self.world.terrain.snapped_waypoint(
            x, y, z if z > 0 else TERRAIN_CLEARANCE
        )
        self.drone.enqueue_waypoint(waypoint)
        self.drone_is_done = False
        self._sync_destination_from_queue()
        self.waypoint_markers.refresh(self.drone.waypoints)
        print(f"Enqueued waypoint: {[x, y, z]}. Queue length: {len(self.drone.waypoints)}")

    # ------------------------------------------------------------------
    # Per frame
    # ------------------------------------------------------------------

    def update(self, task):
        dt = globalClock.getDt()

        previous_position = self.drone.node.getPos(self.render)
        self.lidar.update(dt, DESTINATION_POSITION)
        self.world.terrain.clamp_drone(
            self.drone, self.drone_bottom_offset, self.drone_ground_radius
        )
        blocked_obstacle = self.world.constrain_movement(previous_position)
        if blocked_obstacle is not None:
            self.lidar.report_movement_blocked(blocked_obstacle)

        is_user_controlling = any(self.drone._keys.values())

        popped = False
        if not is_user_controlling and not self.lidar.avoidance_active:
            while self.drone.has_waypoints() and self.drone.waypoint_reached():
                self.drone.advance_waypoint()
                popped = True
                
                # Track cell waypoint completion
                if self.current_cell is not None:
                    self.sweep_waypoints_remaining_for_cell -= 1
                    if self.sweep_waypoints_remaining_for_cell <= 0:
                        r, c = self.current_cell
                        self.probability_map.mark_visited(c, r)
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

        self.hud.tick(dt, getattr(self.lidar, "last_detections", []))
        return task.cont
