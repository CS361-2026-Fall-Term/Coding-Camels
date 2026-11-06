from panda3d.core import (
    LineSegs, Point3, Vec3, NodePath, BitMask32,
    CollisionBox, CollisionNode, CollisionSegment,
    CollisionTraverser, CollisionHandlerQueue,
    Geom, GeomNode, GeomTriangles, GeomVertexData,
    GeomVertexFormat, GeomVertexWriter, TransparencyAttrib
)
from dataclasses import dataclass, field
from world.collision_masks import (
    LIDAR_COLLISION_MASK,
    PERSON_DETECTOR_MASK,
)
from flight.avoidance import AvoidancePlanner
from sensing.lidar_visual import LidarVisual
import math



@dataclass(frozen=True)
class Detection:
    """A single sensor reading. Frozen — broadcast to multiple consumers."""
    object: NodePath
    object_type: str
    bounds: tuple                    # (min: Point3, max: Point3)
    distance: float
    position: Point3 = field(default_factory=lambda: Point3(0, 0, 0))
    path_segment: Point3 = field(default_factory=lambda: Point3(0, 0, 0))
    direction: Vec3 = field(default_factory=lambda: Vec3(0, 0, 1))
    hit_position: Point3 = field(default_factory=lambda: Point3(0, 0, 0))
    distance_is_estimated: bool = False

class LidarController:
    def __init__(self, app, speed):
        self.app = app
        self.speed = speed
        self.range = 20.0
        # Side-to-side ray coverage includes lanes beyond the drone's footprint.
        self.width = 2.5
        self.height = 2.0
        # Five sideways positions and three heights create fifteen path rays.
        self.side_ray_count = 5
        # The person-cone visualization uses its own 3-by-3 ray layout.
        self.ray_count = 3
        self.height_offsets = (-self.height / 2, 0, self.height / 2)

        self.last_detections: list[Detection] = []

        # LIDAR does not need to scan every rendered frame.
        self.scan_interval = 0.10
        self.scan_elapsed = self.scan_interval
        self.person_scan_interval = 0.10
        self.person_scan_elapsed = self.person_scan_interval

        # Manual movement is stopped when an obstacle is this close.
        # This allows the user to keep rotating while translation is blocked.
        self.manual_stop_distance = max(2.5, self.speed * self.scan_interval * 2.0)
        self.manual_movement_blocked = False

        # Extra distance between the drone's physical bounds and an obstacle. KEEP SMALL for narrow openings.
        self.clearance_margin = 0.25

        self.avoidance_speed = speed
        self.lookahead_distance = self.range
        self.drone_clearance = 0.5
        self.path_corner_offset = 0.05

        # Navigation state (step 11 will extract this)
        self.active = True
        self.route_active = False
        self.route = []
        self.route_index = 1

        # Avoidance state — now owned by AvoidancePlanner
        self.planner = AvoidancePlanner(
                app=self.app,
                speed=speed,
                clearance_margin=self.clearance_margin,
                lookahead_distance=self.lookahead_distance,
                path_corner_offset=self.path_corner_offset,
                drone_clearance=self.drone_clearance,
                )
        self.detected_persons = set()
        self.obstacle_info = []
        self.person_model = getattr(self.app, "personModel", None)
        self.person_bounds = None
        if self.person_model is not None:
            self.person_bounds = self.get_object_bounds(self.person_model)

        # Setup the collision segments used to sense objects in the scene.
        # All segments share one CollisionNode and one traverser pass.
        self.collision_traverser = CollisionTraverser("lidar_traverser")
        self.collision_queue = CollisionHandlerQueue()
        self.collision_node = CollisionNode("lidar_rays")
        self.collision_node.setFromCollideMask(LIDAR_COLLISION_MASK)
        self.collision_node.setIntoCollideMask(BitMask32.allOff())
        self.ray_solids = []
        for i in range(self.side_ray_count):
            for height_offset in self.height_offsets:
                collision_segment = CollisionSegment(
                    Point3(0, 0, 0),
                    Point3(0, 0, 1)
                )
                self.collision_node.addSolid(collision_segment)
                self.ray_solids.append(collision_segment)
        self.collision_segment_np = self.app.render.attachNewNode(self.collision_node)
        self.collision_traverser.addCollider(self.collision_segment_np, self.collision_queue)

        self.person_broadphase_traverser = CollisionTraverser(
            "person_broadphase_traverser"
        )
        self.person_broadphase_queue = CollisionHandlerQueue()
        self.person_broadphase_node = CollisionNode("person_cone_broadphase")
        self.person_broadphase_node.setFromCollideMask(PERSON_DETECTOR_MASK)
        self.person_broadphase_node.setIntoCollideMask(BitMask32.allOff())
        self.person_broadphase_box = CollisionBox(
            Point3(0, self.range / 2, 0),
            self.range * math.tan(math.radians(20.0)),
            self.range / 2,
            self.range * math.tan(math.radians(20.0))
        )
        self.person_broadphase_node.addSolid(self.person_broadphase_box)
        self.person_broadphase_np = self.app.render.attachNewNode(
            self.person_broadphase_node
        )
        self.person_cone_root = self.app.render.attachNewNode(
            "person_detection_cone_visual_root"
        )
        self.person_broadphase_traverser.addCollider(
            self.person_broadphase_np,
            self.person_broadphase_queue
        )

        self.person_los_traverser = CollisionTraverser("person_los_traverser")
        self.person_los_queue = CollisionHandlerQueue()
        self.person_los_node = CollisionNode("person_los_segment")
        self.person_los_node.setFromCollideMask(LIDAR_COLLISION_MASK)
        self.person_los_node.setIntoCollideMask(BitMask32.allOff())
        self.person_los_segment = CollisionSegment(
            Point3(0, 0, 0),
            Point3(0, 0, 1)
        )
        self.person_los_node.addSolid(self.person_los_segment)
        self.person_los_np = self.app.render.attachNewNode(self.person_los_node)
        self.person_los_traverser.addCollider(
            self.person_los_np,
            self.person_los_queue
        )

        # LIDAR visualization
        self.lidar_visual = LidarVisual(
                render=self.app.render,
                scan_range=self.range,
                width=self.width,
                height=self.height,
                scan_interval=self.scan_interval,
                )
        self.person_cone_visual = None
        self.person_cone_outline = None
        self.build_person_cone_visual()

    @property
    def avoidance_active(self):
        """Backward-compat property for main.py; delegates to the planner."""
        return self.planner.avoidance_active

    def update_visual(self, pos, direction, obstacle_detected):
        self.lidar_visual.update(pos, direction, obstacle_detected)

    def update_heading_visual(self, dt, obstacle_detected=False, target=None):
        drone_pos = Point3(self.app.drone.node.getPos(self.app.render))
        drone_forward = self.app.drone.get_forward_direction()
        self.lidar_visual.update_from_drone(
            dt, drone_pos, drone_forward, obstacle_detected, target
        )

    # ------------------------------------------------------------------
    # OBJECT BOUNDS AND GEOMETRY
    # ------------------------------------------------------------------

    def get_object_bounds(self, obstacle):
        """
        Get an object's tight bounding box in world coordinates.

        The returned minimum and maximum points are aligned with the
        world's X, Y, and Z axes.
        """
        result = obstacle.getTightBounds(self.app.render)
        if result is None:
            return None
        obstacle_min, obstacle_max = result
        return obstacle_min, obstacle_max

    # ------------------------------------------------------------------
    # TRAJECTORY AND OBJECT DETECTION
    # ------------------------------------------------------------------

    def get_upcoming_segments(self, waypoints):
        """
        Return the portions of a trajectory within the lookahead distance.

        Each returned segment contains:
        (start point, end point, distance along the trajectory).
        """
        current_pos = Point3(self.app.drone.node.getPos())
        segments = []
        remaining_distance = self.lookahead_distance
        distance_travelled = 0.0

        for waypoint in waypoints:
            waypoint = Point3(waypoint)
            segment_length = (waypoint - current_pos).length()
            if segment_length < 0.0001:
                current_pos = waypoint
                continue
            if segment_length > remaining_distance:
                direction = waypoint - current_pos
                direction.normalize()
                segment_end = current_pos + direction * remaining_distance
                segments.append((Point3(current_pos), Point3(segment_end), distance_travelled))
                break
            segments.append((Point3(current_pos), Point3(waypoint), distance_travelled))
            distance_travelled += segment_length
            remaining_distance -= segment_length
            current_pos = waypoint
            if remaining_distance <= 0:
                break
        return segments

    def get_detected_objects(self, waypoints):
        """
        Detect tagged objects intersecting the upcoming trajectory.

        Multiple CollisionSegments are stored in one CollisionNode. All segments
        are updated before the traverser runs, so each trajectory segment
        only requires one collision traversal.
        """
        segments = self.get_upcoming_segments(waypoints)
        detections = []
        for start, end, path_distance in segments:
            direction = end - start
            segment_length = direction.length()
            if segment_length == 0:
                continue
            direction.normalize()

            # Calculate a horizontal perpendicular vector for the corridor.
            side = Vec3(-direction.y, direction.x, 0)
            if side.length() == 0:
                side = Vec3(1, 0, 0)
            else:
                side.normalize()

            # Position every ray before running the collision traverser.
            ray_origins = []
            ray_index = 0

            for i in range(self.side_ray_count):
                if self.side_ray_count == 1:
                    side_offset = 0
                else:
                    side_offset = (
                        -self.width
                        + (2 * self.width * i / (self.side_ray_count - 1))
                    )

                for height_offset in self.height_offsets:
                    ray_origin = (
                        start
                        + side * side_offset
                        + Vec3(0, 0, height_offset)
                    )

                    ray_solid = self.ray_solids[ray_index]
                    ray_solid.setPointA(ray_origin)
                    ray_solid.setPointB(ray_origin + direction * segment_length)
                    ray_origins.append(Point3(ray_origin))
                    ray_index += 1

            # One traversal checks all configured rays against the scene.
            self.collision_queue.clearEntries()
            self.collision_traverser.traverse(self.app.render)

            for i in range(self.collision_queue.getNumEntries()):
                entry = self.collision_queue.getEntry(i)

                # Identify which ray solid produced this collision.
                hit_ray = entry.getFrom()
                ray_index = -1
                for index, ray_solid in enumerate(self.ray_solids):
                    if hit_ray == ray_solid:
                        ray_index = index
                        break

                if ray_index == -1:
                    continue

                # This is the specific object that the ray hit.
                hit_node = entry.getIntoNodePath()
                object_type = hit_node.getNetTag("object_type")
                if object_type == "":
                    continue

                # The collision node stores a reference to its visual model.
                if not hit_node.hasPythonTag("lidar_object"):
                    continue
                hit_object = hit_node.getPythonTag("lidar_object")

                if not entry.hasSurfacePoint():
                    continue
                hit_position = entry.getSurfacePoint(self.app.render)
                ray_origin = ray_origins[ray_index]
                hit_distance = (hit_position - ray_origin).length()

                # Keep the reported hit within this trajectory segment.
                # The CollisionSegment is finite; this is an extra safety check.
                if hit_distance > segment_length:
                    continue

                total_distance = path_distance + hit_distance

                # Several rays may hit the same object. Keep only its
                # closest detection and calculate its bounds only once.
                existing_detection = None
                for existing in detections:
                    if existing.object == hit_object:
                        existing_detection = existing
                        break

                if existing_detection is None:
                    bounds = self.get_object_bounds(hit_object)
                    if bounds is None:
                        continue

                    detection = Detection(
                        object=hit_object,
                        object_type=object_type,
                        position=Point3(hit_object.getPos(self.app.render)),
                        bounds=bounds,
                        distance=total_distance,
                        path_segment=Point3(start),
                        direction=Vec3(direction),
                        hit_position=Point3(hit_position),
                        distance_is_estimated=False,
                    )
                    detections.append(detection)
                elif total_distance < existing_detection.distance:
                    idx = detections.index(existing_detection)
                    detections[idx] = Detection(
                        object=existing_detection.object,
                        object_type=existing_detection.object_type,
                        position=existing_detection.position,
                        bounds=existing_detection.bounds,
                        distance=total_distance,
                        path_segment=Point3(start),
                        direction=Vec3(direction),
                        hit_position=Point3(hit_position),
                        distance_is_estimated=existing_detection.distance_is_estimated,
                    )

        detections.sort(key=self.get_distance) # sorts detections by distance in ascending order
        return detections

    def get_distance(self, detection):
        return detection.distance

    # ------------------------------------------------------------------
    # PERSON DETECTION REPORTING
    #
    # NOTE: This section handles reporting of person detections.
    # It is NOT the same as the person detection PBI. this is if the person is
    # in the drone's path, not in the drone's cone based detection.
    #
    # For the person detection PBI, adjust this to match the logic used in that system.
    # ------------------------------------------------------------------


    def scan_for_person(self) -> Detection | None:
        """
        Use one cone proxy to find a candidate, then check line of sight.

        Returns a Detection if the person is confirmed visible, else None.
        """

        drone = self.app.drone
        origin = Point3(drone.node.getPos(self.app.render))
        origin.z += getattr(self.app, "drone_bottom_offset", 0.0)
        heading = math.radians(drone.node.getH(self.app.render))
        forward = Vec3(-math.sin(heading), math.cos(heading), 0)
        right = Vec3(forward.y, -forward.x, 0)
        angle = math.radians(45.0)
        direction = forward * math.cos(angle) + Vec3(0, 0, -math.sin(angle))
        cone_up = forward * math.sin(angle) + Vec3(0, 0, math.cos(angle))
        _, sensor_range = self.update_person_cone_pose(origin, direction)

        self.person_broadphase_queue.clearEntries()
        self.person_broadphase_traverser.traverse(self.app.render)
        if self.person_broadphase_queue.getNumEntries() == 0:
            return None

        person = self.person_model
        if person is None or self.person_bounds is None:
            return None
        person_min, person_max = self.person_bounds
        person_center = (person_min + person_max) / 2
        to_person = person_center - origin
        distance = to_person.length()
        person_radius = ((person_max - person_min) * 0.5).length()
        if distance == 0 or distance > sensor_range + person_radius:
            return None

        angle_margin = math.degrees(
            math.atan2(person_radius, max(distance, 0.001))
        )
        depth = to_person.dot(direction)
        horizontal_angle = math.degrees(
            math.atan2(abs(to_person.dot(right)), depth)
        )
        vertical_angle = math.degrees(
            math.atan2(abs(to_person.dot(cone_up)), depth)
        )
        if (
            depth <= 0
            or horizontal_angle > 20.0 + angle_margin
            or vertical_angle > 20.0 + angle_margin
        ):
            return None

        self.person_los_segment.setPointA(origin)
        self.person_los_segment.setPointB(person_center)
        self.person_los_queue.clearEntries()
        self.person_los_traverser.traverse(self.app.render)

        first_hit = None
        for i in range(self.person_los_queue.getNumEntries()):
            entry = self.person_los_queue.getEntry(i)
            if not entry.hasSurfacePoint():
                continue
            hit_position = entry.getSurfacePoint(self.app.render)
            hit_distance = (hit_position - origin).length()
            if first_hit is None or hit_distance < first_hit[0]:
                hit_node = entry.getIntoNodePath()
                first_hit = (
                    hit_distance,
                    hit_node.getNetTag("object_type"),
                    hit_node
                )

        if first_hit is None:
            return None
        hit_distance, object_type, hit_node = first_hit
        if object_type != "person" or not hit_node.hasPythonTag("lidar_object"):
            return None

        detected_person = hit_node.getPythonTag("lidar_object")
        return Detection(
            object=detected_person,
            object_type="person",
            position=Point3(detected_person.getPos(self.app.render)),
            bounds=self.person_bounds,
            distance=hit_distance,
        )

    def get_person_sensor_range(self, origin):
        """Extend the rays enough to reach terrain when the drone is high."""
        ground_height = getattr(self.app, "ground_height", None)
        if ground_height is None:
            return self.range
        vertical_gap = max(0.0, origin.z - ground_height)
        shallowest_angle = math.radians(45.0 - 20.0)
        terrain_distance = vertical_gap / math.sin(shallowest_angle) + 5.0
        return max(self.range, terrain_distance)

    def update_person_cone_pose(self, origin, direction=None):
        """Pose and scale the detection proxy and its attached visualization."""
        if direction is None:
            heading = math.radians(
                self.app.drone.node.getH(self.app.render)
            )
            forward = Vec3(-math.sin(heading), math.cos(heading), 0)
            direction = (
                forward * math.cos(math.radians(45.0))
                + Vec3(0, 0, -math.sin(math.radians(45.0)))
            )
        sensor_range = self.get_person_sensor_range(origin)
        self.person_broadphase_np.setPos(self.app.render, origin)
        self.person_broadphase_np.lookAt(self.app.render, origin + direction)
        self.person_broadphase_np.setScale(sensor_range / self.range)
        self.person_cone_root.setPos(self.app.render, origin)
        self.person_cone_root.lookAt(self.app.render, origin + direction)
        self.person_cone_root.setScale(sensor_range / self.range)
        return direction, sensor_range

    def get_person_cone_directions(self, direction, right, cone_up):
        """Return nine rays spread 20 degrees around the sensor centerline."""
        directions = []
        angle_offsets = (-20.0, 0.0, 20.0)
        for horizontal_angle in angle_offsets:
            horizontal_spread = math.tan(math.radians(horizontal_angle))
            for vertical_angle in angle_offsets:
                vertical_spread = math.tan(math.radians(vertical_angle))
                ray_direction = Vec3(
                    direction
                    + right * horizontal_spread
                    + cone_up * vertical_spread
                )
                ray_direction.normalize()
                directions.append(ray_direction)
        return directions

    def build_person_cone_visual(self):
        """Draw the translucent detector cone in proxy-local coordinates."""
        # The broadphase node is aimed down 45 degrees during person scans.
        # Build along its local +Y axis so the visual receives that same pose
        # exactly once, and inherit its altitude-dependent range scale.
        direction = Vec3(0, 1, 0)
        right = Vec3(1, 0, 0)
        cone_up = Vec3(0, 0, 1)
        directions = self.get_person_cone_directions(direction, right, cone_up)
        endpoints = [ray_direction * self.range for ray_direction in directions]

        # The detector applies independent +/-20 degree horizontal and
        # vertical limits, which form a square pyramid capped at sensor range.
        vertex_data = GeomVertexData(
            "person_detection_cone",
            GeomVertexFormat.getV3c4(),
            Geom.UHStatic
        )
        vertex_writer = GeomVertexWriter(vertex_data, "vertex")
        color_writer = GeomVertexWriter(vertex_data, "color")
        vertex_writer.addData3f(0, 0, 0)
        color_writer.addData4f(1.0, 0.45, 0.05, 0.40)
        for point in endpoints:
            vertex_writer.addData3f(point)
            color_writer.addData4f(1.0, 0.45, 0.05, 0.40)

        triangles = GeomTriangles(Geom.UHStatic)
        # Triangulate each side using all three detector rays on its edge.
        for column in range(2):
            triangles.addVertices(0, column + 1, column + 2)
            triangles.addVertices(0, 7 + column, 8 + column)
        for row in range(2):
            triangles.addVertices(0, row * 3 + 3, (row + 1) * 3 + 3)
            triangles.addVertices(0, row * 3 + 1, (row + 1) * 3 + 1)

        # Close the range cap with the detector's full 3-by-3 endpoint grid.
        for row in range(2):
            for column in range(2):
                top_left = row * 3 + column + 1
                top_right = top_left + 1
                bottom_left = top_left + 3
                bottom_right = bottom_left + 1
                triangles.addVertices(top_left, top_right, bottom_right)
                triangles.addVertices(top_left, bottom_right, bottom_left)
        triangles.closePrimitive()

        cone_geom = Geom(vertex_data)
        cone_geom.addPrimitive(triangles)
        cone_node = GeomNode("person_detection_cone")
        cone_node.addGeom(cone_geom)
        self.person_cone_visual = self.person_cone_root.attachNewNode(
            cone_node
        )
        self.person_cone_visual.setTransparency(TransparencyAttrib.MAlpha)
        self.person_cone_visual.setTwoSided(True)
        self.person_cone_visual.setLightOff()
        self.person_cone_visual.setDepthTest(True)
        self.person_cone_visual.setDepthWrite(False)
        self.person_cone_visual.setBin("transparent", 0)

        # Keep the detector's existing boundary rays visible over the fill.
        lines = LineSegs()
        lines.setColor(1.0, 0.75, 0.15, 1.0)
        lines.setThickness(2.5)

        for endpoint in endpoints:
            lines.moveTo(0, 0, 0)
            lines.drawTo(endpoint)

        for row in range(self.ray_count):
            first = row * self.ray_count
            lines.moveTo(endpoints[first])
            for column in range(1, self.ray_count):
                lines.drawTo(endpoints[first + column])
        for column in range(self.ray_count):
            lines.moveTo(endpoints[column])
            for row in range(1, self.ray_count):
                lines.drawTo(endpoints[row * self.ray_count + column])

        self.person_cone_outline = self.person_cone_root.attachNewNode(
            lines.create()
        )
        self.person_cone_outline.setLightOff()
        self.person_cone_outline.setDepthTest(True)
        self.person_cone_outline.setDepthWrite(False)
        self.person_cone_outline.setBin("transparent", 1)

        origin = Point3(self.app.drone.node.getPos(self.app.render))
        origin.z += getattr(self.app, "drone_bottom_offset", 0.0)
        self.update_person_cone_pose(origin)

    def update_person_detector(self, dt):
        """Throttled person scan. Returns Detection if found this tick, else None."""
        self.person_scan_elapsed += dt
        if self.person_scan_elapsed < self.person_scan_interval:
            return None
        self.person_scan_elapsed = 0.0
        return self.scan_for_person()

    def get_obstacle_detections(self, detections):
        """
        Filter the detected objects to return obstacles only.

        People and other tagged objects should not automatically trigger
        obstacle avoidance.
        """
        obstacle_detections = []
        for detection in detections:
            if detection.object_type == "obstacle":
                obstacle_detections.append(detection)
        return obstacle_detections

    def extract_obstacle_info(self, detections):
        """
        Extract useful obstacle information for other systems.

        NOTE: PBI-8 can use this information to determine how much
        the drone needs to adjust its altitude.
        """
        obstacle_info = []

        for detection in detections:
            obstacle_min, obstacle_max = detection.bounds
            position = Point3(
                (obstacle_min.x + obstacle_max.x) / 2,
                (obstacle_min.y + obstacle_max.y) / 2,
                (obstacle_min.z + obstacle_max.z) / 2
            )

            obstacle_info.append({
                "object": detection.object,
                "name": detection.object.getName(),
                "object_type": detection.object_type,
                "position": position,
                "distance": detection.distance,
                "height": obstacle_max.z - obstacle_min.z,
                "bottom_z": obstacle_min.z,
                "top_z": obstacle_max.z,
                "bounds": detection.bounds,
                "distance_is_estimated": detection.distance_is_estimated
            })
        return obstacle_info

    def report_movement_blocked(self, obstacle):
        self.planner.report_movement_blocked(obstacle)

    # ------------------------------------------------------------------
    # DRONE MOVEMENT AND NAVIGATION
    # ------------------------------------------------------------------

    def move_toward(self, target, dt):
        """
        Rotate toward a waypoint, then move at the configured avoidance speed.

        The drone does not translate until its heading is aligned with the
        waypoint. The attached heading indicator and LIDAR visual follow yaw.
        """
        current_pos = Point3(self.app.drone.node.getPos())
        target = Point3(target)

        if not self.app.drone.face_point(target, dt):
            return False

        direction = target - current_pos
        distance = direction.length()
        if distance < 0.1:
            self.app.drone.node.setPos(target)
            return True
        direction.normalize()
        movement = self.avoidance_speed * dt
        if movement >= distance:
            self.app.drone.node.setPos(target)
            return True
        self.app.drone.node.setPos(current_pos + direction * movement)
        return False

    def update_route(self, dt):
        """
        Move along a supplied sequence of route waypoints.

        The route is preserved while avoidance is taking place.
        """
        if self.route_index >= len(self.route):
            self.route_active = False
            self.app.drone_is_done = True

            print("LIDAR: Flight route complete.")

            self.lidar_visual.clear()
            return

        target = self.route[self.route_index]
        reached = self.move_toward(target, dt)

        if reached:
            self.route_index += 1


    def scan_manual_movement(self, drone_pos, movement):
        """Scan in the direction of the manual movement being requested."""
        direction = Vec3(movement)
        if direction.length() == 0:
            return []
        direction.normalize()

        scan_target = Point3(drone_pos + direction * self.lookahead_distance)
        detections = self.get_detected_objects([scan_target])
        obstacle_detections = self.get_obstacle_detections(detections)
        self.obstacle_info = self.extract_obstacle_info(obstacle_detections)

        # The visual corridor follows yaw; collision segments follow movement.
        facing_direction = self.app.drone.get_forward_direction()
        self.update_visual(drone_pos, Vec3(facing_direction), len(obstacle_detections) > 0)
        self.lidar_visual.visual_elapsed = 0.0
        return obstacle_detections

    def update(self, dt, destination):
        """
        Main LIDAR and navigation update.

        LIDAR stays enabled, but collision scans are performed only when
        the drone intends to translate. The visible sensing corridor follows
        the drone's yaw even while it rotates in place.

        Manual translation is scanned in its requested movement direction.
        Autonomous translation is scanned along the planned route.
        """
        drone = self.app.drone
        self.last_detections = []
        is_user_controlling = any(drone._keys.values())
        if is_user_controlling and not self.route_active:
            drone.update_heading(dt)
        person_detection = self.update_person_detector(dt)
        if person_detection is not None:
            self.last_detections = [person_detection]  # or appended below
        drone_pos = Point3(drone.node.getPos(self.app.render))
        if not self.route_active and destination is not None:
            current_destination = Point3(
                destination[0], destination[1], destination[2]
            )
            if self.planner.trip_destination is None or (
                current_destination - self.planner.trip_destination
            ).length() >= 0.001:
                self.planner.trip_destination = Point3(current_destination)
                self.planner.reset_for_new_destination()
                self.app.drone_is_done = False
                destination_blocker = self.planner.get_destination_blocking_obstacle(
                    current_destination, self.planner.get_known_obstacles()
                )
                if destination_blocker is not None:
                    self.planner.remember_obstacles([destination_blocker])
                    self.planner.stop_for_blocked_destination(
                        destination_blocker, current_destination
                    )
        # --------------------------------------------------------------
        # MANUAL CONTROL
        # --------------------------------------------------------------
        if is_user_controlling and not self.route_active:
            if self.planner.avoidance_active:
                self.planner.cancel_avoidance_for_manual()

            movement = drone.get_movement_delta(dt, destination, self.speed)

            # Q/E-only rotation does not need a forward collision scan.
            if movement.length() < 0.000001:
                self.obstacle_info = []
                self.manual_movement_blocked = False
                self.scan_elapsed = self.scan_interval
                self.update_heading_visual(dt, False)
                return

            self.scan_elapsed += dt
            if self.scan_elapsed >= self.scan_interval:
                self.scan_elapsed = 0.0
                obstacle_detections = self.scan_manual_movement(
                    drone_pos,
                    movement
                )

                self.manual_movement_blocked = False
                for detection in obstacle_detections:
                    if detection.distance <= self.manual_stop_distance:
                        self.manual_movement_blocked = True
                        break
            else:
                self.update_heading_visual(dt, self.manual_movement_blocked)

            # Stop translation near an obstacle, but leave Q/E rotation active.
            if not self.manual_movement_blocked:
                drone.apply_movement(movement)
            return

        # An occupied destination ends autonomous movement until the user
        # supplies a different destination. Manual movement remains available.
        if self.planner.destination_blocked_obstacle is not None and not self.route_active:
            self.obstacle_info = []
            self.update_heading_visual(dt, True, self.planner.trip_destination)
            return


        # --------------------------------------------------------------
        # AUTONOMOUS AVOIDANCE
        # --------------------------------------------------------------
        if self.planner.avoidance_active:
            self.planner.avoidance_scan_elapsed += dt
            if (
                self.planner.avoidance_index < len(self.planner.avoidance_waypoints)
                and self.planner.avoidance_scan_elapsed >= self.scan_interval
            ):
                self.planner.avoidance_scan_elapsed = 0.0
                current_waypoint = self.planner.avoidance_waypoints[
                    self.planner.avoidance_index
                ]
                detections = self.get_detected_objects([current_waypoint])
                obstacle_detections = self.get_obstacle_detections(detections)
                if obstacle_detections:
                    current_pos = Point3(drone.node.getPos(self.app.render))
                    self.planner.remember_obstacles(obstacle_detections)
                    known_obstacles = self.planner.get_known_obstacles()
                    known_rectangles = self.planner.get_expanded_obstacle_rectangles(
                        known_obstacles
                    )
                    if not self.planner.segment_is_clear(
                        current_pos, current_waypoint, known_rectangles
                    ):
                        self.planner.start_avoidance(
                            obstacle_detections[0],
                            self.planner.avoidance_target,
                            obstacle_detections,
                        )
                        if self.planner.avoidance_active:
                            self.planner.update_avoidance(dt)
                        self.update_heading_visual(dt, True)
                        return
            self.planner.update_avoidance(dt)
            self.update_heading_visual(dt, False)
            return

        # --------------------------------------------------------------
        # DETERMINE THE AUTONOMOUS TARGET AND UPCOMING ROUTE
        # --------------------------------------------------------------
        if self.route_active:
            if self.route_index >= len(self.route):
                self.route_active = False
                self.app.drone_is_done = True
                self.obstacle_info = []
                self.update_heading_visual(dt, False)
                return
            upcoming_waypoints = self.route[self.route_index:]
            target = Point3(upcoming_waypoints[0])
        else:
            if destination is None:
                self.obstacle_info = []
                self.update_heading_visual(dt, False)
                return
            target = Point3(destination[0], destination[1], destination[2])
            if self.planner.trip_destination is None or (
                target - self.planner.trip_destination).length() >= 0.001:
                self.planner.trip_destination = Point3(target)
                self.planner.reset_for_new_destination()
                self.app.drone_is_done = False
            upcoming_waypoints = [target]

        # Rotate in place until aligned. Do not perform forward collision scans
        # or translate during this phase.
        is_facing_target = drone.update_heading(dt, target)
        if not is_facing_target:
            self.obstacle_info = []
            self.scan_elapsed = self.scan_interval
            self.update_heading_visual(dt, False, target)
            return

        movement = drone.get_movement_delta(dt, target, self.speed)
        if movement.length() < 0.000001:
            self.obstacle_info = []
            self.update_heading_visual(dt, False, target)
            return

        # --------------------------------------------------------------
        # AUTONOMOUS MOVEMENT: SCAN BEFORE TRANSLATING
        # --------------------------------------------------------------
        self.scan_elapsed += dt
        if self.scan_elapsed < self.scan_interval:
            if self.planner.avoidance_blocked:
                return
            drone.apply_movement(movement)
            if self.route_active:
                new_pos = Point3(drone.node.getPos(self.app.render))
                if (target - new_pos).length() < 0.1:
                    drone.node.setPos(target)
                    self.route_index += 1
            self.update_heading_visual(dt, False, target)
            return

        self.scan_elapsed = 0.0
        detections = self.get_detected_objects(upcoming_waypoints)
        obstacle_detections = self.get_obstacle_detections(detections)
        self.obstacle_info = self.extract_obstacle_info(obstacle_detections)
        self.planner.remember_obstacles(obstacle_detections)

        # The visible corridor follows yaw, while the scan follows the route.
        facing_direction = Vec3(target) - drone_pos
        if facing_direction.length() == 0:
            facing_direction = drone.get_forward_direction()
        self.update_visual(drone_pos, Vec3(facing_direction), len(obstacle_detections) > 0)
        self.lidar_visual.visual_elapsed = 0.0
                
        avoidance_goal = (
            self.planner.trip_destination
            if not self.route_active and self.planner.trip_destination is not None
            else target
        )
        known_obstacles = (
            self.planner.get_known_obstacles()
            if not self.route_active
            else obstacle_detections
        )
        known_rectangles = self.planner.get_expanded_obstacle_rectangles(
            known_obstacles
        )
        known_path_blocked = not self.planner.segment_is_clear(
            drone_pos,
            Point3(avoidance_goal.x, avoidance_goal.y, drone_pos.z),
            known_rectangles,
        )
        if obstacle_detections or known_path_blocked:
            self.planner.start_avoidance(
                obstacle_detections[0] if obstacle_detections else None,
                avoidance_goal,
                obstacle_detections,
            )
            if self.planner.avoidance_active:
                self.planner.update_avoidance(dt)
                return
            if self.planner.avoidance_blocked:
                return

        self.planner.avoidance_blocked = False
        drone.apply_movement(movement)
        if self.route_active:
            new_pos = Point3(drone.node.getPos(self.app.render))
            if (target - new_pos).length() < 0.1:
                drone.node.setPos(target)
                self.route_index += 1
