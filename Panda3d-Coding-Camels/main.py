from direct.showbase.ShowBase import ShowBase
from panda3d.core import (
    ShaderTerrainMesh, Vec3, Vec4,
    TextNode, AmbientLight, DirectionalLight,
    Material, Point3, CollisionNode, CollisionRay,
    CollisionTraverser, CollisionHandlerQueue, BitMask32
)
from direct.gui.OnscreenText import OnscreenText
from direct.gui.DirectGui import DirectButton, DirectEntry
from drone import Drone, DroneLabel
from minimap import Minimap
from lidar import LidarController, add_lidar_collision_box, add_lidar_collision_mask
from obstacles import ObstacleManager
from ground_collision import GroundHeightIndex
import math
import random

from panda3d.core import loadPrcFileData
loadPrcFileData("", "model-cache-dir")
loadPrcFileData("", "model-cache-textures #f")


STARTING_POSITION = [10, 10, 10]
DESTINATION_POSITION = [0, 0, 0]
ELEVATION_OFFSET = 80.0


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

        self.terrainModel = self.loader.loadModel("assets/rw.obj")
        self.terrainModel.setTwoSided(True)

        # Tag the terrain so other systems can identify it.
        self.terrainModel.setTag("object_type", "terrain")

        terrain = self.terrainModel.find("**/terrain")
        if terrain.isEmpty():
            raise RuntimeError("Could not find the terrain node in assets/rw.obj")
        terrain_material = Material()
        terrain_material.setAmbient(Vec4(0.12, 0.28, 0.10, 1))
        terrain_material.setDiffuse(Vec4(0.12, 0.28, 0.10, 1))
        terrain_material.setSpecular(Vec4(0, 0, 0, 1))
        terrain_material.setShininess(0)
        terrain.setMaterial(terrain_material, 1)
        self.terrainModel.reparentTo(self.render)
        self.terrainModel.setPos(0, 0, -1 * ELEVATION_OFFSET)
        self.terrainModel.setHpr(0, 90, 0)
        self.terrainModel.setScale(5.0)
        self.terrainModel.reparent_to(self.render)


        # Build once: flight queries inspect only nearby indexed triangles.
        self.ground_index = GroundHeightIndex.from_model(terrain, self.render)

        # ------------------------------------------------------------------
        # TERRAIN HEIGHT COLLISION EXAMPLE
        #
        # This is the existing Panda3D collision-ray example.
        # It is separate from the LIDAR sensing system.
        # ------------------------------------------------------------------

        terrain.set_collide_mask(CollisionNode.get_default_collide_mask())
        add_lidar_collision_mask(terrain)
        my_traverser = CollisionTraverser()
        my_queue = CollisionHandlerQueue()

        # Setup the ray node and attach it to render (do this once during init)
        ray_node = CollisionNode("z_picker_ray")
        ray_node.setIntoCollideMask(BitMask32.allOff())
        ray_solid = CollisionRay()
        ray_node.add_solid(ray_solid)
        ray_np = self.render.attach_new_node(ray_node)

        # Register the ray with the traverser
        my_traverser.add_collider(ray_np, my_queue)

        #  Function to query the Z coordinate at any given X and Y
        def get_z_height(x, y):
            # Position the ray high above the target coordinates, pointing straight down
            ray_solid.set_origin(Point3(x, y, 1000.0))
            ray_solid.set_direction(Vec3(0, 0, -1))

            # Run the collision test against the scene
            my_traverser.traverse(self.render)

            if my_queue.get_num_entries() > 0:
                # Sort so the highest surface hit is first
                print("collision detected for the z coordinate for the person position")
                my_queue.sort_entries()
                entry = my_queue.get_entry(0)

                # Extract the exact 3D point of impact relative to world space
                hit_point = entry.get_surface_point(self.render)

                # Return the Z coordinate
                return hit_point.get_z()

            # Return None if the ray missed the object entirely
            return 0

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
        PERSON_Z_POSITION = get_z_height(PERSON_X_POSITION,PERSON_Y_POSITION)
        self.personModel.setPos(PERSON_X_POSITION, PERSON_Y_POSITION, PERSON_Z_POSITION)
        self.personModel.setHpr(0, 90, 0)
        self.personModel.setScale(5.0)
        self.personModel.reparent_to(self.render)

        # Give the missing person a collision volume so LIDAR can sense it.
        add_lidar_collision_box(self.personModel)

        print("THE PERSON MODEL IS AT LOCATION: "+ str(PERSON_X_POSITION) +", " + str(PERSON_Y_POSITION)+", " + str(PERSON_Z_POSITION))


        self.terrain_node = ShaderTerrainMesh()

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
        self.ground_xy = None
        self.ground_height = None
        self.keep_drone_above_ground()

        # Initialize LIDAR after the drone has been created.
        self.lidar = LidarController(self, self.drone.get_speed())

        # Create randomly positioned obstacles with LIDAR collision volumes.
        self.obstacle_manager = ObstacleManager(self)
        self.obstacle_manager.clear_starting_position()
        self.keep_drone_above_ground()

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

        # Add instructions
        self.inst1 = OnscreenText(text="[Space]: Raise Altitude", style=1, fg=(1, 1, 1, 1), scale=.05,
                        shadow=(0, 0, 0, 1), parent=base.a2dTopLeft,
                        pos=(0.08, -0.06 - 0.04), align=TextNode.ALeft)
        self.inst2 = OnscreenText(text="[Control]: Lower Altitude", style=1, fg=(1, 1, 1, 1), scale=.05,
                        shadow=(0, 0, 0, 1), parent=base.a2dTopLeft,
                        pos=(0.08, -0.12 - 0.04), align=TextNode.ALeft)
        self.inst3 = OnscreenText(text="[Mouse]: Panning and Zooming", style=1, fg=(1, 1, 1, 1), scale=.05,
                        shadow=(0, 0, 0, 1), parent=base.a2dTopLeft,
                        pos=(0.08, -0.18 - 0.04), align=TextNode.ALeft)
        self.status_label = OnscreenText(text="", style=1, fg=(1, 1, 1, 1), scale=0.05,
                        shadow=(0, 0, 0, 1), parent=base.a2dTopLeft,
                        pos=(0.08, -0.28), align=TextNode.ALeft)
        self.person_found_label = OnscreenText(
                        text="", style=1, fg=(0.2, 1, 0.2, 1), scale=0.12,
                        shadow=(0, 0, 0, 1), parent=self.aspect2d,
                        pos=(0, 0), align=TextNode.ACenter)

        global entry
        entry = DirectEntry(
            scale=0.07, initialText="0,0,0", numLines=1,
            parent=base.a2dTopLeft,
            command=self.confirm_coord
        )
        entry.setPos(0.08, -0.12, -0.4)
        self.button = DirectButton(
            text=(
                "Confirm",
            ),
            scale=0.05,
            parent=base.a2dTopLeft,
            pos=(0.9, -0.12, -0.4),
            command=self.confirm_coord
        )
        self.inst4 = OnscreenText(text=f"Destination: {DESTINATION_POSITION}", style=1, fg=(1, 1, 1, 1), scale=.05,
                shadow=(0, 0, 0, 1), parent=base.a2dTopLeft,
                pos=(0.08, -0.44 - 0.04), align=TextNode.ALeft)

        self.cam_distance = 20.0
        self.cam_heading = 0.0
        self.cam_pitch = 20.0
        self.last_mouse_pos = None

        self.drone.bind_keys(self)
        self.drone_label = DroneLabel(self.render, self.drone.node)

        self.taskMgr.add(self.update, "update")

    def keep_drone_above_ground(self):
        """Clamp the drone's bottom to terrain after any movement source."""
        position = self.drone.node.getPos(self.render)

        # define map boundaires
        min_bound, max_bound = self.terrainModel.getTightBounds(self.render)
        min_x, max_x = min_bound.x, max_bound.x
        min_y, max_y = min_bound.y, max_bound.y

        clamped_x = max(min_x, min(position.x, max_x))
        clamped_y = max(min_y, min(position.y, max_y))

        if clamped_x != position.x or clamped_y != position.y:
            self.drone.node.setX(self.render, clamped_x)
            self.drone.node.setY(self.render, clamped_y)
            position = self.drone.node.getPos(self.render)

        xy = (position.x, position.y)
        if xy != self.ground_xy:
            radius = self.drone_ground_radius
            self.ground_height = self.ground_index.max_height(
                position.x - radius, position.y - radius,
                position.x + radius, position.y + radius,
            )
            self.ground_xy = xy
        if self.ground_height is not None:
            minimum_z = self.ground_height - self.drone_bottom_offset + 0.05
            if position.z < minimum_z:
                self.drone.node.setZ(self.render, minimum_z)

    def confirm_coord(self, text=None):
        entered_with_keyboard = text is not None
        if text is None:
            text = entry.get()
        entry["focus"] = 0
        if entered_with_keyboard:
            # DirectEntry handles Enter in the same event that invokes this
            # command. Clear focus again after that event finishes so the
            # entry cannot reclaim keyboard input for the following frame.
            self.taskMgr.remove("release_destination_entry_focus")
            self.taskMgr.doMethodLater(
                0.01,
                self.release_destination_entry_focus,
                "release_destination_entry_focus"
            )
        try:
            coords = [float(x.strip()) for x in text.split(",")]
            if len(coords) != 3:
                print(ValueError("Please enter exactly three coordinates."))
            global DESTINATION_POSITION
            DESTINATION_POSITION = coords
            self.drone_is_done = False
            self.inst4.setText(f"Destination: {DESTINATION_POSITION}")
            print(f"Destination position set to: {DESTINATION_POSITION}")
        except ValueError as e:
            print(f"Invalid input: {e}")


        ''' This section causing weird visual bugs when a new target destination is set,
            commenting out for now '''
     #   rad_h = math.radians(self.cam_heading)
     #   rad_p = math.radians(self.cam_pitch)
     #   cam_x = -self.cam_distance * math.cos(rad_p) * math.sin(rad_h)
     #   cam_y = self.cam_distance * math.cos(rad_p) * math.cos(rad_h)
     #   cam_z = self.cam_distance * math.sin(rad_p)
     #   target_pos = self.drone.node.getPos()

     #   # Set new camera position orbiting target
     #   self.droneCamera.setPos(target_pos + Vec3(cam_y, cam_x, cam_z))

        # Always keep the camera locked onto the drone node
        self.droneCamera.lookAt(self.drone.node)

    def release_destination_entry_focus(self, task):
        """Release keyboard focus after DirectEntry's Enter event completes."""
        entry["focus"] = 0
        entry.guiItem.setFocus(False)
        return task.done

        '''This is causing a NameError, works without it?'''
    #   return task.cont if task else None

    def update(self, task):
        dt = globalClock.getDt()

        # LIDAR stays enabled and follows the drone's yaw.
        # Collision scans are coordinated with intended movement:
        # rotation alone does not trigger a forward collision scan.
        # Manual movement is stopped when an obstacle is too close,
        # while autonomous movement can use the avoidance planner.
        previous_position = self.drone.node.getPos(self.render)
        self.lidar.update(dt, DESTINATION_POSITION)
        self.keep_drone_above_ground()
        blocked_obstacle = self.obstacle_manager.constrain_movement(
            previous_position
        )
        if blocked_obstacle is not None:
            self.lidar.report_movement_blocked(blocked_obstacle)

        is_user_controlling = any(self.drone._keys.values())
        
        # Check whether the drone has reached its normal destination.
        # Do not mark it as done while an avoidance maneuver or
        # standalone/search trajectory is still active.
        if (
            not self.lidar.route_active
            and not self.lidar.avoidance_active
            and not is_user_controlling
        ):
            drone_pos = self.drone.node.getPos()
            destination = Point3(*DESTINATION_POSITION)
            distance = (drone_pos - destination).length()
            if distance < 0.1 and not self.drone_is_done:
                self.drone_is_done = True

        self.drone_label.update()
        self.status_label.setText(self.drone.vertical_state)
        return task.cont

main().run()
