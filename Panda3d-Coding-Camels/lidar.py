from panda3d.core import (
    LineSegs, Point3, Vec3, BitMask32,
    CollisionBox, CollisionNode, CollisionSegment,
    CollisionTraverser, CollisionHandlerQueue,
    Geom, GeomNode, GeomTriangles, GeomVertexData,
    GeomVertexFormat, GeomVertexWriter, TransparencyAttrib
)
import math

# LIDAR uses its own collision bit so it does not interfere with the
# existing terrain-height collision ray in main.py.
LIDAR_COLLISION_MASK = BitMask32.bit(21)
PERSON_DETECTOR_MASK = BitMask32.bit(22)


def add_lidar_collision_box(node):
    """
    Attach a bounding-box collision solid to a tagged scene object.

    The collision solid lets a CollisionSegment detect the object. The
    original model remains responsible for its visual appearance.
    """
    object_type = node.getNetTag("object_type")
    if object_type == "":
        return None

    if node.hasPythonTag("lidar_collision_node"):
        return node.getPythonTag("lidar_collision_node")

    result = node.getTightBounds(node)
    if result is None:
        print(f"LIDAR: Could not create collision bounds for {node.getName()}.")
        return None

    object_min, object_max = result
    center = (object_min + object_max) / 2
    half_x = max((object_max.x - object_min.x) / 2, 0.001)
    half_y = max((object_max.y - object_min.y) / 2, 0.001)
    half_z = max((object_max.z - object_min.z) / 2, 0.001)

    collision_node = CollisionNode(f"{node.getName()}_lidar_collision")
    collision_node.setFromCollideMask(BitMask32.allOff())
    collision_node.setIntoCollideMask(LIDAR_COLLISION_MASK)
    if object_type == "person":
        collision_node.setIntoCollideMask(
            LIDAR_COLLISION_MASK | PERSON_DETECTOR_MASK
        )
    collision_node.addSolid(CollisionBox(center, half_x, half_y, half_z))

    collision_node_path = node.attachNewNode(collision_node)
    collision_node_path.setPythonTag("lidar_object", node)
    node.setPythonTag("lidar_collision_node", collision_node_path)

    return collision_node_path


def add_lidar_collision_mask(node):
    """Let LIDAR segments hit this node without changing its other masks."""
    node.setCollideMask(node.getCollideMask() | LIDAR_COLLISION_MASK)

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

        # LIDAR does not need to scan every rendered frame.
        self.scan_interval = 0.10
        self.scan_elapsed = self.scan_interval
        self.person_scan_interval = 0.10
        self.person_scan_elapsed = self.person_scan_interval
        self.visual_elapsed = self.scan_interval
        # Manual movement is stopped when an obstacle is this close.
        # This allows the user to keep rotating while translation is blocked.
        self.manual_stop_distance = max(2.5, self.speed * self.scan_interval * 2.0)
        self.manual_movement_blocked = False

        # Extra distance between the drone's physical bounds and an obstacle. KEEP SMALL for narrow openings.
        self.clearance_margin = 0.25

        self.avoidance_speed = speed
        self.lookahead_distance = self.range
        # Used only if Panda3D cannot retrieve the drone's actual bounding box.
        self.drone_clearance = 0.5
        # Small offset that keeps planned waypoints outside obstacle boundaries.
        self.path_corner_offset = 0.05

        # Current navigation state
        self.active = True
        self.route_active = False
        self.avoidance_active = False
        self.avoidance_blocked = False

        self.route = []
        self.route_index = 1
        self.avoidance_waypoints = []
        self.avoidance_index = 0
        self.avoidance_scan_elapsed = 0.0
        self.avoidance_target = None
        self.trip_destination = None
        self.known_obstacles = {}
        self.collision_clearance = {}
        self.destination_blocked_obstacle = None

        # Current obstacle information
        self.avoid_obstacle = None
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
        self.visual = None
        self.visual_direction = Vec3(1, 0, 0)
        self.person_cone_visual = None
        self.person_cone_outline = None
        self.build_person_cone_visual()

    # ------------------------------------------------------------------
    # LIDAR VISUALIZATION
    # ------------------------------------------------------------------

    def update_visual(self, pos, direction, obstacle_detected):
        """
        Draw the projected LIDAR sensing corridor.

        The corridor follows the supplied direction instead of always
        pointing along the world's X axis.
        """
        if self.visual is not None:
            self.visual.removeNode()
            self.visual = None
        direction = Vec3(direction)
        if direction.length() == 0:
            return
        direction.normalize()

        # Calculate a horizontal perpendicular vector for the corridor.
        side = Vec3(-direction.y, direction.x, 0)

        if side.length() == 0:
            side = Vec3(1, 0, 0)
        else:
            side.normalize()
        end_pos = pos + direction * self.range

        # The color indicates whether an obstacle is currently detected.
        lines = LineSegs()
        if obstacle_detected:
            lines.setColor(1, 0, 0, 1)
        else:
            lines.setColor(0, 1, 0, 1)
        lines.setThickness(3)

        # Four corners at the beginning and end of the sensing corridor.
        start_corners = [
            pos + side * self.width + Vec3(0, 0, self.height / 2),
            pos - side * self.width + Vec3(0, 0, self.height / 2),
            pos - side * self.width - Vec3(0, 0, self.height / 2),
            pos + side * self.width - Vec3(0, 0, self.height / 2)
        ]

        end_corners = [
            end_pos + side * self.width + Vec3(0, 0, self.height / 2),
            end_pos - side * self.width + Vec3(0, 0, self.height / 2),
            end_pos - side * self.width - Vec3(0, 0, self.height / 2),
            end_pos + side * self.width - Vec3(0, 0, self.height / 2)
        ]

        for i in range(4):
            next_index = (i + 1) % 4
            lines.moveTo(start_corners[i])
            lines.drawTo(start_corners[next_index])
            lines.moveTo(end_corners[i])
            lines.drawTo(end_corners[next_index])
            lines.moveTo(start_corners[i])
            lines.drawTo(end_corners[i])
        self.visual = self.app.render.attachNewNode(lines.create())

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

    def expand_bounds(self, bounds, amount_x, amount_y, amount_z):
        """
        Expand a bounding box by a specified amount in each direction.

        This accounts for the drone's size and the required clearance.
        """
        obstacle_min, obstacle_max = bounds
        expanded_min = Point3(
            obstacle_min.x - amount_x,
            obstacle_min.y - amount_y,
            obstacle_min.z - amount_z
        )
        expanded_max = Point3(
            obstacle_max.x + amount_x,
            obstacle_max.y + amount_y,
            obstacle_max.z + amount_z
        )
        return expanded_min, expanded_max

    def segment_intersects_box(self, start, end, bounds):
        """
        Check whether a line segment intersects an axis-aligned box.

        This uses the slab intersection method. It is used both for
        projected trajectory detection and for checking avoidance paths.
        """
        box_min, box_max = bounds
        direction = end - start
        entry_parameter = 0.0
        exit_parameter = 1.0
        axes = [
            (start.x, direction.x, box_min.x, box_max.x),
            (start.y, direction.y, box_min.y, box_max.y),
            (start.z, direction.z, box_min.z, box_max.z)
        ]

        for origin, movement, minimum, maximum in axes:
            if abs(movement) < 0.000001:
                if origin < minimum or origin > maximum:
                    return False
            else:
                first = (minimum - origin) / movement
                second = (maximum - origin) / movement
                if first > second:
                    first, second = second, first
                entry_parameter = max(entry_parameter, first)
                exit_parameter = min(exit_parameter, second)
                if entry_parameter > exit_parameter:
                    return False
        return True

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
                    if existing["object"] == hit_object:
                        existing_detection = existing
                        break

                if existing_detection is None:
                    bounds = self.get_object_bounds(hit_object)
                    if bounds is None:
                        continue

                    detection = {
                        "object": hit_object,
                        "object_type": object_type,
                        "position": Point3(hit_object.getPos(self.app.render)),
                        "bounds": bounds,
                        "distance": total_distance,
                        "path_segment": Point3(start),
                        "direction": Vec3(direction),
                        "hit_position": Point3(hit_position),
                        "distance_is_estimated": False
                    }
                    detections.append(detection)
                elif total_distance < existing_detection["distance"]:
                    existing_detection["distance"] = total_distance
                    existing_detection["path_segment"] = Point3(start)
                    existing_detection["direction"] = Vec3(direction)
                    existing_detection["hit_position"] = Point3(hit_position)

        detections.sort(key=self.get_distance) # sorts detections by distance in ascending order
        return detections

    def get_distance(self, detection):
        return detection["distance"]

    # ------------------------------------------------------------------
    # PERSON DETECTION REPORTING
    #
    # NOTE: This section handles reporting of person detections.
    # It is NOT the same as the person detection PBI. this is if the person is
    # in the drone's path, not in the drone's cone based detection.
    #
    # For the person detection PBI, adjust this to match the logic used in that system.
    # ------------------------------------------------------------------

    def report_person_detections(self, detections):
        """
        Report newly detected missing-person objects.

        Future search algorithm integration:
        Replace or extend the print statement below with the search
        algorithm's missing-person notification/event handler.

        The person is deliberately NOT passed to obstacle avoidance.
        """
        for detection in detections:
            if detection["object_type"] != "person":
                continue
            person = detection["object"]
            person_name = person.getName()
            if person_name not in self.detected_persons:
                self.detected_persons.add(person_name)
                print("LIDAR: Missing person detected.")
                print("  Position:", detection["position"])
                if hasattr(self.app, "person_found_label"):
                    self.app.person_found_label.setText("PERSON FOUND!")
                # SEARCH ALGORITHM INTEGRATION:
                # Notify the search algorithm that the person was found.
                # For example:
                # self.app.search_algorithm.person_detected(
                #     detection["position"]
                # )

    def scan_for_person(self):
        """Use one cone proxy to find a candidate, then check line of sight."""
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
            return

        person = self.person_model
        if person is None or self.person_bounds is None:
            return
        person_min, person_max = self.person_bounds
        person_center = (person_min + person_max) / 2
        to_person = person_center - origin
        distance = to_person.length()
        person_radius = ((person_max - person_min) * 0.5).length()
        if distance == 0 or distance > sensor_range + person_radius:
            return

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
            return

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
            return
        hit_distance, object_type, hit_node = first_hit
        if object_type != "person" or not hit_node.hasPythonTag("lidar_object"):
            return

        detected_person = hit_node.getPythonTag("lidar_object")
        self.report_person_detections([{
            "object": detected_person,
            "object_type": "person",
            "position": Point3(detected_person.getPos(self.app.render)),
            "distance": hit_distance
        }])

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
        self.person_scan_elapsed += dt
        if self.person_scan_elapsed < self.person_scan_interval:
            return
        self.person_scan_elapsed = 0.0
        self.scan_for_person()

    def get_obstacle_detections(self, detections):
        """
        Filter the detected objects to return obstacles only.

        People and other tagged objects should not automatically trigger
        obstacle avoidance.
        """
        obstacle_detections = []
        for detection in detections:
            if detection["object_type"] == "obstacle":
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
            obstacle_min, obstacle_max = detection["bounds"]
            position = Point3(
                (obstacle_min.x + obstacle_max.x) / 2,
                (obstacle_min.y + obstacle_max.y) / 2,
                (obstacle_min.z + obstacle_max.z) / 2
            )

            obstacle_info.append({
                "object": detection["object"],
                "name": detection["object"].getName(),
                "object_type": detection["object_type"],
                "position": position,
                "distance": detection["distance"],
                "height": obstacle_max.z - obstacle_min.z,
                "bottom_z": obstacle_min.z,
                "top_z": obstacle_max.z,
                "bounds": detection["bounds"],
                "distance_is_estimated": detection["distance_is_estimated"]
            })
        return obstacle_info

    def remember_obstacles(self, detections):
        """Retain obstacle bounds for the current destination trip."""
        for detection in detections:
            obstacle = detection["object"]
            self.known_obstacles[obstacle] = {
                "object": obstacle,
                "object_type": detection["object_type"],
                "bounds": detection["bounds"],
                "distance": detection.get("distance", math.inf),
                "distance_is_estimated": detection.get(
                    "distance_is_estimated", True
                )
            }

    def get_known_obstacles(self):
        """Return remembered bounds in the detection format used by planning."""
        return list(self.known_obstacles.values())

    def get_destination_blocking_obstacle(self, destination, obstacles):
        """Return an obstacle whose safety bounds contain the destination."""
        horizontal_radius = self.get_drone_horizontal_clearance_radius()
        _, _, half_z = self.get_drone_half_dimensions()
        candidates = {detection["object"]: detection for detection in obstacles}
        obstacle_manager = getattr(self.app, "obstacle_manager", None)
        if obstacle_manager is not None:
            for obstacle in obstacle_manager.obstacles:
                if obstacle in candidates:
                    continue
                bounds = self.get_object_bounds(obstacle)
                if bounds is None:
                    continue
                candidates[obstacle] = {
                    "object": obstacle,
                    "object_type": "obstacle",
                    "bounds": bounds
                }

        for detection in candidates.values():
            extra_clearance = self.collision_clearance.get(
                detection["object"], 0.0
            )
            horizontal_clearance = (
                horizontal_radius + self.clearance_margin + extra_clearance
            )
            expanded_min, expanded_max = self.expand_bounds(
                detection["bounds"],
                horizontal_clearance,
                horizontal_clearance,
                half_z + self.clearance_margin
            )
            if (
                expanded_min.x <= destination.x <= expanded_max.x
                and expanded_min.y <= destination.y <= expanded_max.y
                and expanded_min.z <= destination.z <= expanded_max.z
            ):
                return detection
        return None

    def stop_for_blocked_destination(self, detection, destination):
        """Stop autonomous travel and report an obstacle occupying the goal."""
        obstacle = detection["object"]
        self.avoidance_active = False
        self.avoidance_waypoints = []
        self.avoidance_index = 0
        self.avoidance_target = None
        self.avoid_obstacle = obstacle
        self.avoidance_blocked = True
        self.destination_blocked_obstacle = obstacle
        self.app.drone_is_done = False
        obstacle_name = obstacle.getName()
        print(
            "LIDAR: Unable to reach destination "
            f"({destination.x:.2f}, {destination.y:.2f}, {destination.z:.2f}); "
            f"it is occupied by obstacle '{obstacle_name}'. Enter a new destination."
        )

    def report_movement_blocked(self, obstacle):
        """Use the movement guard's collision as feedback for route planning."""
        if any(self.app.drone._keys.values()) and not self.route_active:
            return

        bounds = self.get_object_bounds(obstacle)
        if bounds is None:
            return

        self.collision_clearance[obstacle] = min(
            self.collision_clearance.get(obstacle, 0.0)
            + max(0.5, self.speed * self.scan_interval),
            4.0
        )

        detection = {
            "object": obstacle,
            "object_type": "obstacle",
            "bounds": bounds,
            "distance": 0.0,
            "distance_is_estimated": True
        }
        self.remember_obstacles([detection])

        if self.route_active:
            if self.route_index >= len(self.route):
                return
            goal = Point3(self.route[self.route_index])
        elif self.avoidance_active and self.avoidance_target is not None:
            goal = Point3(self.avoidance_target)
        elif self.trip_destination is not None:
            goal = Point3(self.trip_destination)
        else:
            return

        self.start_avoidance(detection, goal, [detection])

    # ------------------------------------------------------------------
    # AVOIDANCE PATH PLANNING
    # ------------------------------------------------------------------

    def get_drone_half_dimensions(self):
        """
        Get the drone's actual half-width, half-depth, and half-height.

        This uses the drone model's bounding box so the path planner
        accounts for the size of the drone rather than the LIDAR width.
        """
        result = self.app.drone.node.getTightBounds(self.app.render)
        if result is None:
            return (
                self.drone_clearance,
                self.drone_clearance,
                self.drone_clearance
            )
        drone_min, drone_max = result
        
        half_x = (drone_max.x - drone_min.x) / 2
        half_y = (drone_max.y - drone_min.y) / 2
        half_z = (drone_max.z - drone_min.z) / 2

        return half_x, half_y, half_z

    def get_drone_horizontal_clearance_radius(self):
        """Match the yaw-independent footprint used by movement collision."""
        drone = self.app.drone
        bounds = getattr(drone, "collision_bounds", None)
        if bounds is not None:
            lower, upper = bounds
            radius = math.hypot(
                max(abs(lower.x), abs(upper.x)),
                max(abs(lower.y), abs(upper.y))
            ) * getattr(drone, "SCALE", 1.0)
            if radius > 0:
                return radius

        half_x, half_y, _ = self.get_drone_half_dimensions()
        return math.hypot(half_x, half_y)

    def get_expanded_obstacle_rectangles(self, obstacle_detections):
        """
        Get the horizontal bounding rectangles of all obstacles.

        Each rectangle is expanded by the drone's actual dimensions
        and the configured safety margin.

        Obstacles that do not overlap the drone's current altitude
        are excluded from horizontal path planning.
        """
        drone_bounds = self.app.drone.node.getTightBounds(self.app.render)
        if drone_bounds is None:
            return []
        drone_min, drone_max = drone_bounds
        _, _, half_z = self.get_drone_half_dimensions()
        horizontal_radius = self.get_drone_horizontal_clearance_radius()
        rectangles = []
        for detection in obstacle_detections:
            obstacle_min, obstacle_max = detection["bounds"]
            extra_clearance = self.collision_clearance.get(
                detection["object"], 0.0
            )

            # Only obstacles that overlap the drone's current vertical space.
            if obstacle_max.z + self.clearance_margin < drone_min.z:
                continue
            if obstacle_min.z - self.clearance_margin > drone_max.z:
                continue

            # Expand the obstacle based on the physical drone size.
            # This ensures the entire drone can safely fit through an opening
            # Movement collision uses a yaw-independent circular footprint.
            # Using the same radius here keeps planned corners outside the
            # boundary that would otherwise cause movement to be rolled back.
            horizontal_margin = self.clearance_margin + extra_clearance
            min_x = obstacle_min.x - horizontal_radius - horizontal_margin
            max_x = obstacle_max.x + horizontal_radius + horizontal_margin
            min_y = obstacle_min.y - horizontal_radius - horizontal_margin
            max_y = obstacle_max.y + horizontal_radius + horizontal_margin
            rectangles.append((min_x, max_x, min_y, max_y))
        return rectangles

    def point_inside_rectangle(self, point, rectangle):
        """
        Check whether a point is inside a 2D obstacle rectangle.
        """
        min_x, max_x, min_y, max_y = rectangle
        return (min_x < point.x < max_x and min_y < point.y < max_y)

    def segment_intersects_rectangle(self, start, end, rectangle):
        """
        Check whether a line segment passes through a 2D rectangle.

        Boundary-only contact is allowed because the rectangle has
        already been expanded by the drone size and safety margin.

        This allows the planner to use narrow openings without
        unnecessarily treating every boundary contact as a collision.
        """
        min_x, max_x, min_y, max_y = rectangle

        dx = end.x - start.x
        dy = end.y - start.y

        if self.point_inside_rectangle(start, rectangle):
            if self.point_inside_rectangle(end, rectangle):
                return True

            exit_distances = [
                (start.x - min_x, "x", -1),
                (max_x - start.x, "x", 1),
                (start.y - min_y, "y", -1),
                (max_y - start.y, "y", 1)
            ]
            _, exit_axis, exit_direction = min(exit_distances)
            if exit_axis == "x":
                exits_outward = dx * exit_direction > 0
            else:
                exits_outward = dy * exit_direction > 0
            return not exits_outward

        entry_parameter = 0.0
        exit_parameter = 1.0

        axes = [
            (start.x, dx, min_x, max_x),
            (start.y, dy, min_y, max_y)
        ]

        for origin, movement, minimum, maximum in axes:
            if abs(movement) < 0.000001:
                if origin <= minimum or origin >= maximum:
                    return False
            else:
                first = (minimum - origin) / movement
                second = (maximum - origin) / movement
                if first > second:
                    first, second = second, first
                entry_parameter = max(entry_parameter, first)
                exit_parameter = min(exit_parameter, second)
                if entry_parameter >= exit_parameter:
                    return False
        return entry_parameter < exit_parameter

    def segment_is_clear(self, start, end, rectangles):
        """
        Check whether a path segment is clear of every expanded obstacle.
        """
        for rectangle in rectangles:
            if self.segment_intersects_rectangle(start, end, rectangle):
                return False
        return True

    def create_avoidance_path(self, start, goal, rectangles):
        """
        Find the shortest horizontal path around all registered obstacles.

        This uses a visibility graph:
        - The drone's current position and destination are graph nodes.
        - Each obstacle contributes four candidate corner nodes.
        - Two nodes can connect if the segment between them is clear.
        - Dijkstra's algorithm finds the shortest safe route.

        Because all obstacles are considered together, the resulting
        route can pass through gaps between obstacles when there is
        enough physical clearance for the drone.
        """
        start = Point3(start)
        goal = Point3(goal)

        # Plan horizontal movement at the drone's current altitude.
        horizontal_goal = Point3(goal.x, goal.y, start.z)
        nodes = [Point3(start), Point3(horizontal_goal)]

        # Add four candidate waypoints around each expanded obstacle.
        for rectangle in rectangles:
            min_x, max_x, min_y, max_y = rectangle
            offset = self.path_corner_offset
            corners = [
                Point3(min_x - offset, min_y - offset, start.z),
                Point3(min_x - offset, max_y + offset, start.z),
                Point3(max_x + offset, min_y - offset, start.z),
                Point3(max_x + offset, max_y + offset, start.z)
            ]
            for corner in corners:
                # Do not add a waypoint if it is inside another obstacle.
                blocked = False
                for other_rectangle in rectangles:
                    if self.point_inside_rectangle(corner, other_rectangle):
                        blocked = True
                        break
                if blocked:
                    continue

                # Avoid duplicate nodes.
                duplicate = False

                for existing_node in nodes:
                    if (corner - existing_node).length() < 0.01:
                        duplicate = True
                        break
                if not duplicate:
                    nodes.append(corner)

        # --------------------------------------------------------------
        # Construct the visibility graph.
        #
        # Each node stores the other nodes it can safely travel to.
        # The edge weight is the distance between those nodes.
        # --------------------------------------------------------------

        graph = []
        for i in range(len(nodes)):
            graph.append([])
        for i in range(len(nodes)):
            for j in range(i + 1, len(nodes)):
                if self.segment_is_clear(
                    nodes[i],
                    nodes[j],
                    rectangles
                ):
                    distance = (nodes[j] - nodes[i]).length()
                    graph[i].append((j, distance))
                    graph[j].append((i, distance))

        # --------------------------------------------------------------
        # Dijkstra's shortest path algorithm.
        # --------------------------------------------------------------

        distances = []
        for i in range(len(nodes)):
            distances.append(math.inf)
        previous = [None] * len(nodes)
        visited = [False] * len(nodes)
        distances[0] = 0.0
        for step in range(len(nodes)):
            current = None
            smallest_distance = math.inf
            for i in range(len(nodes)):
                if not visited[i] and distances[i] < smallest_distance:
                    current = i
                    smallest_distance = distances[i]
            if current is None:
                break
            if current == 1:
                break
            visited[current] = True
            for neighbor, edge_distance in graph[current]:
                new_distance = distances[current] + edge_distance
                if new_distance < distances[neighbor]:
                    distances[neighbor] = new_distance
                    previous[neighbor] = current
        # No path was found.
        if distances[1] == math.inf:
            return []
        # Reconstruct the path from the destination back to the start.
        path_indices = []
        current = 1
        while current is not None:
            path_indices.append(current)
            if current == 0:
                break
            current = previous[current]
        if path_indices[-1] != 0:
            return []
        path_indices.reverse()
        # Remove the starting position from the returned path.
        path = []
        for index in path_indices[1:]:
            path.append(Point3(nodes[index]))
        # If the destination has a different altitude, change altitude
        # after completing the horizontal portion of the route.
        if abs(goal.z - start.z) > 0.001:
            path.append(Point3(goal))
        return path

    def path_is_clear_3d(self, waypoints, obstacle_detections):
        """
        Check a 3D path against expanded obstacle bounding boxes.
        This is used for the above-obstacle fallback.
        """
        _, _, half_z = self.get_drone_half_dimensions()
        horizontal_radius = self.get_drone_horizontal_clearance_radius()

        for detection in obstacle_detections:
            bounds = detection["bounds"]
            horizontal_clearance = (
                horizontal_radius
                + self.clearance_margin
                + self.collision_clearance.get(detection["object"], 0.0)
            )
            expanded_bounds = self.expand_bounds(
                bounds,
                horizontal_clearance,
                horizontal_clearance,
                half_z + self.clearance_margin
            )
            for i in range(len(waypoints) - 1):
                if self.segment_intersects_box(
                    waypoints[i],
                    waypoints[i + 1],
                    expanded_bounds
                ):
                    return False
        return True

    def create_above_avoidance_path(self, start, goal, obstacle_detections):
        """
        Create an alternate path above obstacles.

        Flying below obstacles is intentionally not supported due to vertical height PBI.
        This is only attempted if no horizontal path is available.
        """
        half_x, half_y, half_z = self.get_drone_half_dimensions()
        highest_obstacle = start.z

        for detection in obstacle_detections:
            obstacle_max = detection["bounds"][1]
            if obstacle_max.z > highest_obstacle:
                highest_obstacle = obstacle_max.z
        above_height = (
            highest_obstacle
            + half_z
            + self.clearance_margin
            + self.path_corner_offset
        )
        path = [
            Point3(start.x, start.y, above_height),
            Point3(goal.x, goal.y, above_height),
            Point3(goal)
        ]
        full_path = [Point3(start)] + path
        if self.path_is_clear_3d(full_path, obstacle_detections):
            return path
        return []

    def create_local_avoidance_path(self, start, target, rectangles, detection):
        """Find a short safe route that keeps progress toward the target."""
        direction = Point3(target) - Point3(start)
        direction.z = 0
        if direction.length() < 0.000001:
            return []
        direction.normalize()

        obstacle_min, obstacle_max = detection["bounds"]
        obstacle_radius = max(
            (obstacle_max.x - obstacle_min.x) / 2,
            (obstacle_max.y - obstacle_min.y) / 2
        )
        distance = min(
            self.lookahead_distance,
            max(
                4.0,
                detection["distance"]
                + obstacle_radius
                + self.clearance_margin
                + self.path_corner_offset
                + 1.0
            )
        )
        local_goal = Point3(start) + direction * distance
        local_goal.z = start.z
        return self.create_avoidance_path(start, local_goal, rectangles)

    def start_avoidance(self, detection, target, obstacle_detections):
        """
        Calculate and begin the shortest known safe route to the destination.
        """
        current_pos = Point3(self.app.drone.node.getPos())
        target = Point3(target)
        horizontal_target = Point3(target.x, target.y, current_pos.z)
        self.remember_obstacles(obstacle_detections)
        known_obstacles = self.get_known_obstacles()
        rectangles = self.get_expanded_obstacle_rectangles(known_obstacles)
        if not self.route_active:
            destination_blocker = self.get_destination_blocking_obstacle(
                target, known_obstacles
            )
            if destination_blocker is not None:
                if self.destination_blocked_obstacle != destination_blocker["object"]:
                    self.stop_for_blocked_destination(
                        destination_blocker, target
                    )
                return False
        blocking_detection = None
        for candidate in known_obstacles:
            candidate_rectangles = self.get_expanded_obstacle_rectangles(
                [candidate]
            )
            if candidate_rectangles and not self.segment_is_clear(
                current_pos, horizontal_target, candidate_rectangles
            ):
                blocking_detection = candidate
                break

        # The sensing corridor can see objects that do not block the route.
        if blocking_detection is None:
            self.avoidance_active = False
            self.avoidance_waypoints = []
            self.avoidance_index = 0
            self.avoidance_target = None
            self.avoidance_blocked = False
            return False

        # Plan all the way to the real destination, including remembered
        # obstacles that may not be visible in this scan.
        path = self.create_avoidance_path(current_pos, target, rectangles)

        if not path:
            path = self.create_above_avoidance_path(
                current_pos,
                target,
                known_obstacles
            )

        if not path:
            if not self.avoidance_blocked:
                print("LIDAR: No safe avoidance path found.")
            self.avoidance_active = False
            self.avoidance_waypoints = []
            self.avoidance_index = 0
            self.avoidance_blocked = True
            return False

        self.avoidance_waypoints = path
        self.avoidance_index = 0
        self.avoidance_scan_elapsed = 0.0
        self.avoidance_target = Point3(target)
        self.avoid_obstacle = blocking_detection["object"]

        self.avoidance_active = True
        self.avoidance_blocked = False

        print("LIDAR: Obstacle detected.")
        print("LIDAR: Pausing original flight path.")
        print("LIDAR: Calculated a safe route around the obstacles.")
        return True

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

    def update_avoidance(self, dt):
        """
        Execute the selected avoidance route.

        Once all avoidance waypoints are reached, the drone resumes its
        original route. The original route index is not reset.
        """
        if not self.avoidance_active:
            return
        if self.avoidance_index >= len(self.avoidance_waypoints):
            self.avoidance_active = False
            self.avoidance_waypoints = []
            self.avoidance_index = 0
            self.avoid_obstacle = None
            self.avoidance_target = None
            self.avoidance_blocked = False

            print("LIDAR: Obstacle cleared.")
            print("LIDAR: Resuming original flight path.")
            return

        target = self.avoidance_waypoints[self.avoidance_index]
        reached = self.move_toward(target, dt)
        if reached:
            self.avoidance_index += 1

    def update_route(self, dt):
        """
        Move along a supplied sequence of route waypoints.

        The route is preserved while avoidance is taking place.
        """
        if self.route_index >= len(self.route):
            self.route_active = False
            self.app.drone_is_done = True

            print("LIDAR: Flight route complete.")

            if self.visual is not None:
                self.visual.removeNode()
                self.visual = None
            return

        target = self.route[self.route_index]
        reached = self.move_toward(target, dt)

        if reached:
            self.route_index += 1

    def update_heading_visual(self, dt, obstacle_detected=False, target=None):
        """Refresh the visible LIDAR corridor so it follows the drone's yaw."""
        self.visual_elapsed += dt
        if self.visual_elapsed < self.scan_interval:
            return
        self.visual_elapsed = 0.0
        drone_pos = Point3(self.app.drone.node.getPos(self.app.render))
        direction = self.app.drone.get_forward_direction()
        if target is not None:
            direction = Vec3(target) - drone_pos
            if direction.length() == 0:
                direction = self.app.drone.get_forward_direction()
        self.visual_direction = Vec3(direction)
        self.update_visual(drone_pos, self.visual_direction, obstacle_detected)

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
        self.visual_direction = Vec3(facing_direction)
        self.update_visual(
            drone_pos,
            self.visual_direction,
            len(obstacle_detections) > 0
        )
        self.visual_elapsed = 0.0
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
        is_user_controlling = any(drone._keys.values())
        if is_user_controlling and not self.route_active:
            drone.update_heading(dt)
        self.update_person_detector(dt)
        drone_pos = Point3(drone.node.getPos(self.app.render))
        if not self.route_active and destination is not None:
            current_destination = Point3(
                destination[0], destination[1], destination[2]
            )
            if self.trip_destination is None or (
                current_destination - self.trip_destination
            ).length() >= 0.001:
                self.trip_destination = Point3(current_destination)
                self.avoidance_active = False
                self.avoidance_waypoints = []
                self.avoidance_index = 0
                self.avoidance_target = None
                self.avoidance_blocked = False
                self.destination_blocked_obstacle = None
                self.app.drone_is_done = False
                destination_blocker = self.get_destination_blocking_obstacle(
                    current_destination, self.get_known_obstacles()
                )
                if destination_blocker is not None:
                    self.remember_obstacles([destination_blocker])
                    self.stop_for_blocked_destination(
                        destination_blocker, current_destination
                    )
        # --------------------------------------------------------------
        # MANUAL CONTROL
        # --------------------------------------------------------------
        if is_user_controlling and not self.route_active:
            # Manual input takes over from an autonomous avoidance maneuver.
            if self.avoidance_active:
                self.avoidance_active = False
                self.avoidance_waypoints = []
                self.avoidance_index = 0
                self.avoid_obstacle = None
                self.avoidance_target = None
                self.avoidance_blocked = False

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
                    if detection["distance"] <= self.manual_stop_distance:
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
        if self.destination_blocked_obstacle is not None and not self.route_active:
            self.obstacle_info = []
            self.update_heading_visual(dt, True, self.trip_destination)
            return

        # --------------------------------------------------------------
        # AUTONOMOUS AVOIDANCE
        # --------------------------------------------------------------
        if self.avoidance_active:
            self.avoidance_scan_elapsed += dt
            if (
                self.avoidance_index < len(self.avoidance_waypoints)
                and self.avoidance_scan_elapsed >= self.scan_interval
            ):
                self.avoidance_scan_elapsed = 0.0
                current_waypoint = self.avoidance_waypoints[self.avoidance_index]
                detections = self.get_detected_objects([current_waypoint])
                obstacle_detections = self.get_obstacle_detections(detections)
                if obstacle_detections:
                    current_pos = Point3(drone.node.getPos(self.app.render))
                    self.remember_obstacles(obstacle_detections)
                    known_obstacles = self.get_known_obstacles()
                    known_rectangles = self.get_expanded_obstacle_rectangles(
                        known_obstacles
                    )
                    if not self.segment_is_clear(
                        current_pos, current_waypoint, known_rectangles
                    ):
                        self.start_avoidance(
                            obstacle_detections[0],
                            self.avoidance_target,
                            obstacle_detections
                        )
                        if self.avoidance_active:
                            self.update_avoidance(dt)
                        self.update_heading_visual(dt, True)
                        return
            self.update_avoidance(dt)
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
            if self.trip_destination is None or (
                target - self.trip_destination
            ).length() >= 0.001:
                self.trip_destination = Point3(target)
                self.avoidance_active = False
                self.avoidance_waypoints = []
                self.avoidance_index = 0
                self.avoidance_target = None
                self.avoidance_blocked = False
                self.destination_blocked_obstacle = None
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
            if self.avoidance_blocked:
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
        self.remember_obstacles(obstacle_detections)

        # The visible corridor follows yaw, while the scan follows the route.
        facing_direction = Vec3(target) - drone_pos
        if facing_direction.length() == 0:
            facing_direction = drone.get_forward_direction()
        self.visual_direction = Vec3(facing_direction)
        self.update_visual(
            drone_pos,
            self.visual_direction,
            len(obstacle_detections) > 0
        )
        self.visual_elapsed = 0.0

        avoidance_goal = (
            self.trip_destination
            if not self.route_active and self.trip_destination is not None
            else target
        )
        known_obstacles = (
            self.get_known_obstacles()
            if not self.route_active
            else obstacle_detections
        )
        known_rectangles = self.get_expanded_obstacle_rectangles(
            known_obstacles
        )
        known_path_blocked = not self.segment_is_clear(
            drone_pos,
            Point3(avoidance_goal.x, avoidance_goal.y, drone_pos.z),
            known_rectangles
        )
        if obstacle_detections or known_path_blocked:
            self.start_avoidance(
                obstacle_detections[0] if obstacle_detections else None,
                avoidance_goal,
                obstacle_detections
            )
            if self.avoidance_active:
                self.update_avoidance(dt)
                return
            if self.avoidance_blocked:
                return
            # If the sensor detected nearby obstacles but the physical drone
            # can still safely follow the original path, normal movement continues.

        self.avoidance_blocked = False
        drone.apply_movement(movement)
        if self.route_active:
            new_pos = Point3(drone.node.getPos(self.app.render))
            if (target - new_pos).length() < 0.1:
                drone.node.setPos(target)
                self.route_index += 1

    # ------------------------------------------------------------------
    # TODO: SEARCH ALGORITHM INTEGRATION
    # ------------------------------------------------------------------

    """
    def set_search_trajectory(self, waypoints):
        """"""
        Set the route supplied by a future search algorithm.

        waypoints should be an ordered list of world-space positions:
        [(x, y, z), (x, y, z), ...]

        Call this when the search algorithm creates or changes its route,
        not on every frame. Repeatedly resetting the route would reset
        the current waypoint index.

        The current drone position is automatically used as the start.
        """"""
        if len(waypoints) == 0:
            print("LIDAR: Cannot set an empty search trajectory.")
            return

        self.route = [Point3(self.app.drone.node.getPos())]

        for waypoint in waypoints:
            if isinstance(waypoint, (list, tuple)):
                waypoint_point = Point3(
                    waypoint[0],
                    waypoint[1],
                    waypoint[2]
                )
            else:
                waypoint_point = Point3(waypoint)
            self.route.append(waypoint_point)

        self.route_index = 1
        self.route_active = True
        self.active = True
        self.avoidance_active = False
        self.avoidance_waypoints = []
        self.app.drone_is_done = False

        print("LIDAR: Search trajectory received.")
    """
