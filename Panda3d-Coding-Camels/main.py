from direct.showbase.ShowBase import ShowBase
from panda3d.core import AmbientLight, DirectionalLight, Material
from world.collision_masks import add_lidar_collision_box 
from world.obstacles import ObstacleManager
from world.terrain import Terrain
from sensing.lidar import LidarController
from flight.drone import Drone
from ui.hud import HUD
from ui.minimap import Minimap
from ui.lidar_corridor_visual import LidarCorridorVisual
from ui.person_cone_visual import PersonConeVisual
from ui.waypoint_markers import WaypointMarkers
from ui.waypoint_entry import WaypointEntry
import math
import random

from panda3d.core import loadPrcFileData
loadPrcFileData("", "model-cache-dir")
loadPrcFileData("", "model-cache-textures #f")


STARTING_POSITION = [0, 0, 0]
DESTINATION_POSITION = [0, 0, 0]
TERRAIN_CLEARANCE = 30.0

PERSON_X_POSITION = random.randint(-200, 200)
PERSON_Y_POSITION = random.randint(-200, 200)


#Lauren - add new showbase for new window? how to connect to existing showbase?

class main(ShowBase):
    def __init__(self):
        ShowBase.__init__(self)


        alight = AmbientLight('alight')
        alight.setColor((0.6, 0.6, 0.6, 1))
        alnp = self.render.attachNewNode(alight)
        self.render.setLight(alnp)

        dlight = DirectionalLight('dlight')
        dlight.setColor((0.4, 0.4, 0.4, 1))
        dlnp = self.render.attachNewNode(dlight)
        dlnp.setHpr(0, -60, 0)
        self.render.setLight(dlnp)
        self.setBackgroundColor((0.569, 0.847, 1.0, 1))

        self.drone_is_done = False

        # Load Terrain
        self.terrain = Terrain(self.render, self.loader)

        # ------------------------------------------------------------------
        # MISSING PERSON MODEL
        # ------------------------------------------------------------------

        self.personModel = self.loader.loadModel("assets/CodingCamelsHumanSitting.obj")
        self.personModel.setTwoSided(True)
        
        # The person is tagged separately from obstacles.
        # LIDAR can detect the person without treating them as an obstacle.
        self.personModel.setTag("object_type", "person")

        person = self.personModel.find("**/human")
        if person.isEmpty():
            raise RuntimeError("Could not find the terrain node in assets/rw.obj")
        person_material = Material()
        person_material.setShininess(0)
        
        # FORCE THE MATERIAL TO BE PURE VIBRANT BLUE (Red=0, Green=0, Blue=1, Alpha=1)
        person_material.setDiffuse((0.0, 0.0, 1.0, 1.0))
        person_material.setAmbient((0.0, 0.0, 0.5, 1.0)) # Darker blue shadow backing

        person.setMaterial(person_material, 1)
        self.personModel.reparentTo(self.render)

        PERSON_Z_POSITION = self.terrain.get_z(PERSON_X_POSITION,PERSON_Y_POSITION)

        self.personModel.setPos(PERSON_X_POSITION, PERSON_Y_POSITION, PERSON_Z_POSITION)
        self.personModel.setHpr(0, 90, 0)
        self.personModel.setScale(5.0)
        self.personModel.reparent_to(self.render)

        # Give the missing person a collision volume so LIDAR can sense it.
        add_lidar_collision_box(self.personModel)

        print("THE PERSON MODEL IS AT LOCATION: "+ str(PERSON_X_POSITION) +", " + str(PERSON_Y_POSITION)+", " + str(PERSON_Z_POSITION))

        # Construct Minimap (birds-eye-view of the entire map)
        self.minimap = Minimap(self)   #try to pass groundObj reference to set view angle???
            # !Need to re-write camera movement to only affect drone camera (on z-axis)!
        #name drone camera (differentiates minimap and drone cameras)
        self.droneCamera = self.camera

        self.drone = Drone(self.render, STARTING_POSITION)

        #Camera - reparented to the drone so the rotation of the drone also moves the camera
        self.camLens.set_fov(90)
        self.camLens.set_near_far(0.1, 50000)
        self.disableMouse()
        self.camera.reparentTo(self.drone.node)
        self.camera.set_pos(0, -15, 5)
        self.camera.lookAt(self.drone.node)

        # The sphere has fixed scale and yaw-only rotation. Cache its bounds.
        lower, upper = self.drone.node.getTightBounds(self.render)
        position = self.drone.node.getPos(self.render)
        self.drone_bottom_offset = lower.z - position.z
        half_x = max(abs(lower.x - position.x), abs(upper.x - position.x))
        half_y = max(abs(lower.y - position.y), abs(upper.y - position.y))
        self.drone_ground_radius = math.hypot(half_x, half_y)

        self.terrain.clamp_drone(
            self.drone, self.drone_bottom_offset, self.drone_ground_radius
        )

        # Initialize LIDAR after the drone has been created.
        self.lidar = LidarController(self, self.drone.get_speed())

        # Construct the LIDAR corridor visual and inject it into sensing.
        # This lives in ui/ because it's an operator indicator, not a sensor reading.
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
            # ray_count defaults to 3; matches the old behavior
        )

        # Create randomly positioned obstacles with LIDAR collision volumes.
        self.obstacle_manager = ObstacleManager(self)
        self.obstacle_manager.clear_starting_position()
        self.terrain.clamp_drone(
            self.drone, self.drone_bottom_offset, self.drone_ground_radius
        )

        # ------------------------------------------------------------------
        # TODO: SEARCH ALGO INTEGRATION
        #
        # NOTE: The LIDAR system currently works w/out a search algo
        # Currently uses DESTINATION_POSITION as the
        # drone's intended destination.
        #
        # When the search algorithm is implemented, it should provide
        # upcoming world-space waypoints to the LIDAR controller.
        #
        # Example:
        #
        # self.search_algorithm = SearchAlgorithm(...)
        #
        # waypoints = self.search_algorithm.get_upcoming_waypoints()
        # self.lidar.set_search_trajectory(waypoints)
        #
        # Call set_search_trajectory() when the planned route changes,
        # not every frame. The LIDAR controller preserves its current
        # waypoint index while it performs obstacle avoidance.
        #
        # Missing-person detection can potentially be connected inside
        # lidar.py's report_person_detections() method??
        # ------------------------------------------------------------------

        self.cam_distance = 20.0
        self.cam_heading = 0.0
        self.cam_pitch = 20.0
        self.last_mouse_pos = None

        self.drone.bind_keys(self)

        self.hud = HUD(
            base=self,
            drone=self.drone,
            get_terrain_z=self.terrain.get_z,
            terrain_clearance=TERRAIN_CLEARANCE,
        )

        self.waypoint_entry = WaypointEntry(
            base=self,
            task_mgr=self.taskMgr,
            on_submit=self._on_waypoint_submitted,
        )

        # ------------------------------------------------------------------
        # INITIAL ROUTE
        #
        # Seed the drone's waypoint queue so it begins flying a patrol
        # immediately. Waypoints are world-space (x, y, z); if you want
        # terrain-relative heights, use get_z_height() here.
        # ------------------------------------------------------------------
        self.waypoint_markers = WaypointMarkers(self.render, self.loader)
        self._load_initial_route()

        # Always keep the camera locked onto the drone node
        self.droneCamera.lookAt(self.drone.node)

        self.taskMgr.add(self.update, "update")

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
        route = [(50, 50), (50, -50), (-50, -50), (-50, 50), (PERSON_X_POSITION, PERSON_Y_POSITION)] #Add a waypoint over person
        # Set z value to at least TERRAIN_CLEARANCE above terrain
        for x, y in route:
            self.drone.enqueue_waypoint(
                self.terrain.snapped_waypoint(x, y, TERRAIN_CLEARANCE)
            )
        self._sync_destination_from_queue()
        self.waypoint_markers.refresh(self.drone.waypoints)

    def _on_waypoint_submitted(self, x, y, z):
        """Handle a validated waypoint submission from WaypointEntry."""
        waypoint = self.terrain.snapped_waypoint(x, y, z if z > 0 else TERRAIN_CLEARANCE)
        self.drone.enqueue_waypoint(waypoint)
        self.drone_is_done = False
        self._sync_destination_from_queue()
        self.waypoint_markers.refresh(self.drone.waypoints)
        print(f"Enqueued waypoint: {[x, y, z]}. Queue length: {len(self.drone.waypoints)}")


    def update(self, task):
        dt = globalClock.getDt()

        previous_position = self.drone.node.getPos(self.render)
        self.lidar.update(dt, DESTINATION_POSITION)
        self.terrain.clamp_drone(
            self.drone, self.drone_bottom_offset, self.drone_ground_radius
        )
        blocked_obstacle = self.obstacle_manager.constrain_movement(previous_position)
        if blocked_obstacle is not None:
            self.lidar.report_movement_blocked(blocked_obstacle)

        is_user_controlling = any(self.drone._keys.values())

        # Pop reached waypoints (only when we're not being manually flown).
        popped = False
        if not is_user_controlling and not self.lidar.avoidance_active:
            while self.drone.has_waypoints() and self.drone.waypoint_reached():
                self.drone.advance_waypoint()
                popped = True
        if popped:
            self._sync_destination_from_queue()
            self.waypoint_markers.refresh(self.drone.waypoints)
        # Existing "arrived at final destination" check. With a queue, the
        # route is done only once the queue is empty.
        if (
            not self.lidar.route_active
            and not self.lidar.avoidance_active
            and not is_user_controlling
        ):
            if not self.drone.has_waypoints():
                self.drone_is_done = True

        self.hud.tick(dt, getattr(self.lidar, "last_detections", []))
        return task.cont

main().run()
