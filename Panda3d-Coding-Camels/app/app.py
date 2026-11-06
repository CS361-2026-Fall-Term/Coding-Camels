"""Composition root. The only file that imports across all layers."""
from direct.showbase.ShowBase import ShowBase
from panda3d.core import loadPrcFileData

loadPrcFileData("", "model-cache-dir")
loadPrcFileData("", "model-cache-textures #f")

from app.config import (
    STARTING_POSITION,
    TERRAIN_CLEARANCE,
    PERSON_X_POSITION,
    PERSON_Y_POSITION,
)
from app.events import EventBus, MissionStarted
from app.lights import setup_lights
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

        self.events = EventBus()
        self.mission_log = MissionLog(self.events)

        '''EVENT BUS TEST'''
        self.events.emit(MissionStarted(scenario_name="smoke test"))

        setup_lights(self.render)
        self.setBackgroundColor((0.569, 0.847, 1.0, 1))

        self.drone_is_done = False

        # World: terrain, person, obstacles (obstacles spawn after drone)
        self.world = World(
            self.render, self.loader,
            (PERSON_X_POSITION, PERSON_Y_POSITION),
        )

        # Minimap (separate window + camera)
        self.minimap = Minimap(self)
        self.droneCamera = self.camera

        # Drone
        self.drone = Drone(self.render, STARTING_POSITION)

        # Camera follows drone
        self.camLens.set_fov(90)
        self.camLens.set_near_far(0.1, 50000)
        self.disableMouse()
        self.camera.reparentTo(self.drone.node)
        self.camera.set_pos(0, -15, 5)
        self.camera.lookAt(self.drone.node)

        # Cache drone bounds for clamping
        lower, upper = self.drone.node.getTightBounds(self.render)
        position = self.drone.node.getPos(self.render)
        self.drone_bottom_offset = lower.z - position.z
        half_x = max(abs(lower.x - position.x), abs(upper.x - position.x))
        half_y = max(abs(lower.y - position.y), abs(upper.y - position.y))
        self.drone_ground_radius = math.hypot(half_x, half_y)
        self.world.terrain.clamp_drone(
            self.drone, self.drone_bottom_offset, self.drone_ground_radius
        )

        # Sensing — created after drone, injected with UI visuals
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

        # Obstacles spawn after drone exists
        self.world.spawn_obstacles(self, self.drone)
        self.world.terrain.clamp_drone(
            self.drone, self.drone_bottom_offset, self.drone_ground_radius
        )

        # UI — HUD, waypoint entry, markers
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

        # Seed the initial route so the drone starts flying immediately
        self._load_initial_route()

        self.droneCamera.lookAt(self.drone.node)
        self.taskMgr.add(self.update, "update")

    # ------------------------------------------------------------------
    # Mission-facing state
    # ------------------------------------------------------------------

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
        if popped:
            self._sync_destination_from_queue()
            self.waypoint_markers.refresh(self.drone.waypoints)

        if (
            not self.lidar.route_active
            and not self.lidar.avoidance_active
            and not is_user_controlling
        ):
            if not self.drone.has_waypoints():
                self.drone_is_done = True

        self.hud.tick(dt, getattr(self.lidar, "last_detections", []))
        return task.cont
