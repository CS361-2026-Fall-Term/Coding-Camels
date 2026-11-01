from panda3d.core import LineSegs, Point3, Vec3
import math


class LidarController:
    def __init__(self, app, speed):
        self.app = app
        self.speed = speed
        self.range = 20.0
        self.width = 1.5
        self.height = 2.0
        self.ray_count = 7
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

        # Current obstacle information
        self.avoid_obstacle = None
        self.detected_persons = set()
        self.obstacle_info = []

        # LIDAR visualization
        self.visual = None
        self.visual_direction = Vec3(1, 0, 0)

        # Objects that the LIDAR can identify.
        # Only objects tagged as "obstacle" will trigger avoidance.
        self.objects = []
        self.obstacles = []

    # ------------------------------------------------------------------
    # OBJECT REGISTRATION
    # ------------------------------------------------------------------

    def register_object(self, node):
        """
        Register an object that the LIDAR should be able to detect.

        Obstacles are also added to the navigation obstacle list so
        the path planner considers them when calculating a route.
        """
        if node not in self.objects:
            self.objects.append(node)
        object_type = node.getNetTag("object_type")
        if object_type == "obstacle":
            if node not in self.obstacles:
                self.obstacles.append(node)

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

    def ray_box_distance(self, origin, direction, max_distance, bounds):
        """
        Calculate the distance at which a ray intersects a bounding box.

        Returns None when the ray misses the box.

        These are simulated LIDAR rays, not physical Panda3D collision
        rays. They allow imported models to be sensed without requiring
        collision geometry to be added to every OBJ file.
        """
        box_min, box_max = bounds
        entry_parameter = 0.0
        exit_parameter = max_distance
        axes = [
            (origin.x, direction.x, box_min.x, box_max.x),
            (origin.y, direction.y, box_min.y, box_max.y),
            (origin.z, direction.z, box_min.z, box_max.z)
        ]

        for origin_value, direction_value, minimum, maximum in axes:
            if abs(direction_value) < 0.000001:
                if origin_value < minimum or origin_value > maximum:
                    return None
            else:
                first = (minimum - origin_value) / direction_value
                second = (maximum - origin_value) / direction_value
                if first > second:
                    first, second = second, first
                entry_parameter = max(entry_parameter, first)
                exit_parameter = min(exit_parameter, second)
                if entry_parameter > exit_parameter:
                    return None
        if entry_parameter <= max_distance:
            return max(0.0, entry_parameter)
        return None

    def get_ray_distance(self, start, direction, bounds):
        """
        Cast several parallel rays across the sensing corridor.

        The closest intersection is returned. Multiple rays will help 
        reduce the likelihood of missing obstacles.
        """
        direction = Vec3(direction)

        if direction.length() == 0:
            return None

        direction.normalize()
        side = Vec3(-direction.y, direction.x, 0)
        if side.length() == 0:
            side = Vec3(1, 0, 0)
        else:
            side.normalize()

        closest_distance = None

        for i in range(self.ray_count):
            if self.ray_count == 1:
                side_offset = 0
            else:
                side_offset = (-self.width + (2 * self.width * i / (self.ray_count - 1)))

            # Three vertical ray positions provide additional coverage.
            for height_offset in (-self.height / 2, 0, self.height / 2):
                ray_origin = (start + side * side_offset + Vec3(0, 0, height_offset))
                distance = self.ray_box_distance(ray_origin, direction, self.range, bounds)
                if distance is not None:
                    if closest_distance is None:
                        closest_distance = distance
                    elif distance < closest_distance:
                        closest_distance = distance
        return closest_distance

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

        Stage 1: Check whether the projected trajectory corridor overlaps
        an object's expanded bounding box.

        Stage 2: Cast simulated rays to estimate the distance to the object.

        The object tag determines whether the result is an obstacle,
        a missing person, or another object type.
        """
        segments = self.get_upcoming_segments(waypoints)
        detections = []
        for obstacle in self.objects:
            object_type = obstacle.getNetTag("object_type")
            if object_type == "":
                continue
            bounds = self.get_object_bounds(obstacle)
            if bounds is None:
                continue
            expanded_bounds = self.expand_bounds(
                bounds,
                self.width,
                self.width,
                self.height / 2
            )
            for start, end, path_distance in segments:
                if self.segment_intersects_box(start, end, expanded_bounds):
                    direction = end - start
                    segment_length = direction.length()
                    if segment_length == 0:
                        continue
                    direction.normalize()
                    ray_distance = self.get_ray_distance(
                        start,
                        direction,
                        bounds
                    )

                    distance_is_estimated = True if ray_distance is None else False

                    # A ray can miss a bounding-box candidate, for
                    # example if the object's geometry is irregular.
                    # In that case, estimate proximity along the segment.
                    if ray_distance is None:
                        center = (bounds[0] + bounds[1]) / 2
                        relative_position = center - start
                        ray_distance = relative_position.dot(direction)
                        if ray_distance < 0:
                            ray_distance = 0
                        if ray_distance > segment_length:
                            ray_distance = segment_length
                    detections.append({
                        "object": obstacle,
                        "object_type": object_type,
                        "position": Point3(obstacle.getPos(self.app.render)),
                        "bounds": bounds,
                        "distance": path_distance + ray_distance,
                        "path_segment": start,
                        "direction": Vec3(direction),
                        "distance_is_estimated": distance_is_estimated
                    })
                    # Only one detection per object is needed.
                    break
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
                # SEARCH ALGORITHM INTEGRATION:
                # Notify the search algorithm that the person was found.
                # For example:
                # self.app.search_algorithm.person_detected(
                #     detection["position"]
                # )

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
            if detection["object_type"] != "obstacle":
                continue

            obstacle_min, obstacle_max = detection["bounds"]

            # Calculate the center position using the bounding box.
            position = Point3(
                (obstacle_min.x + obstacle_max.x) / 2,
                (obstacle_min.y + obstacle_max.y) / 2,
                (obstacle_min.z + obstacle_max.z) / 2
            )

            height = obstacle_max.z - obstacle_min.z

            obstacle_info.append({
                "name": detection["object"].getName(),
                "position": position,
                "distance": detection["distance"],
                "height": height,
                "bottom_z": obstacle_min.z,
                "top_z": obstacle_max.z,
                "bounds": detection["bounds"],
                "distance_is_estimated": detection["distance_is_estimated"]
            })

        return obstacle_info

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

    def get_expanded_obstacle_rectangles(self):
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
        half_x, half_y, half_z = self.get_drone_half_dimensions()
        rectangles = []
        for obstacle in self.obstacles:
            bounds = self.get_object_bounds(obstacle)
            if bounds is None:
                continue
            obstacle_min, obstacle_max = bounds

            # Only obstacles that overlap the drone's current vertical space.
            if obstacle_max.z + self.clearance_margin < drone_min.z:
                continue
            if obstacle_min.z - self.clearance_margin > drone_max.z:
                continue

            # Expand the obstacle based on the physical drone size.
            # This ensures the entire drone can safely fit through an opening
            min_x = (obstacle_min.x - half_x - self.clearance_margin)
            max_x = (obstacle_max.x + half_x + self.clearance_margin)
            min_y = (obstacle_min.y - half_y - self.clearance_margin)
            max_y = (obstacle_max.y + half_y + self.clearance_margin)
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

    def path_is_clear_3d(self, waypoints):
        """
        Check a 3D path against expanded obstacle bounding boxes.
        This is used for the above-obstacle fallback.
        """
        half_x, half_y, half_z = self.get_drone_half_dimensions()
        expanded_amount_x = half_x + self.clearance_margin
        expanded_amount_y = half_y + self.clearance_margin
        expanded_amount_z = half_z + self.clearance_margin

        for obstacle in self.obstacles:
            bounds = self.get_object_bounds(obstacle)
            if bounds is None:
                continue
            expanded_bounds = self.expand_bounds(
                bounds,
                expanded_amount_x,
                expanded_amount_y,
                expanded_amount_z
            )
            for i in range(len(waypoints) - 1):
                if self.segment_intersects_box(
                    waypoints[i],
                    waypoints[i + 1],
                    expanded_bounds
                ):
                    return False
        return True

    def create_above_avoidance_path(self, start, goal):
        """
        Create an alternate path above obstacles.

        Flying below obstacles is intentionally not supported due to vertical height PBI.
        This is only attempted if no horizontal path is available.
        """
        half_x, half_y, half_z = self.get_drone_half_dimensions()
        highest_obstacle = start.z

        for obstacle in self.obstacles:
            bounds = self.get_object_bounds(obstacle)
            if bounds is None:
                continue
            obstacle_max = bounds[1]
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
        if self.path_is_clear_3d(full_path):
            return path
        return []

    def start_avoidance(self, detection, target):
        """
        Calculate and begin a collision-free route to the original target.

        The planner considers all registered obstacles, not just the
        first obstacle detected by LIDAR.
        """
        current_pos = Point3(self.app.drone.node.getPos())
        target = Point3(target)
        rectangles = self.get_expanded_obstacle_rectangles()
        # The sensing corridor may detect an object that is close to
        # the route but does not actually block the physical drone.
        if self.segment_is_clear(
            current_pos,
            Point3(target.x, target.y, current_pos.z),
            rectangles
        ):
            self.avoidance_blocked = False
            return False

        # First try to find a route around the obstacles horizontally.
        path = self.create_avoidance_path(
            current_pos,
            target,
            rectangles
        )

        # If no horizontal route is available, try flying above.
        if not path:
            path = self.create_above_avoidance_path(
                current_pos,
                target
            )

        if not path:
            if not self.avoidance_blocked:
                print("LIDAR: No safe avoidance path found.")
            self.avoidance_blocked = True
            return False

        self.avoidance_waypoints = path
        self.avoidance_index = 0
        self.avoid_obstacle = detection["object"]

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
        Move the drone toward a waypoint at the configured avoidance speed.

        This does not modify the Drone class, so the existing manual
        controls and normal destination movement remain unchanged.
        """
        current_pos = Point3(self.app.drone.node.getPos())
        target = Point3(target)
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
            self.active = False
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

    def update(self, dt, destination):
        """
        Main LIDAR and navigation update.

        This method is called every frame from main.py.

        In normal mode, the existing Drone.update() method still handles
        movement. LIDAR only takes control when an obstacle is detected.

        In route mode, LIDAR follows a sequence of waypoints and handles
        obstacle avoidance along that route.
        """
        drone_pos = Point3(self.app.drone.node.getPos())

        # Manual controls take priority over autonomous LIDAR navigation.
        is_user_controlling = any(self.app.drone._keys.values())

        if is_user_controlling and not self.route_active:
            self.app.drone.update(dt, destination, self.speed)
            return
        if self.avoidance_active:
            self.update_avoidance(dt)
            return
        if self.route_active:
            upcoming_waypoints = self.route[self.route_index:]
        else:
            # STANDALONE FALLBACK:
            # Without a search algorithm, the drone's intended path is
            # simply its current position toward the selected destination.
            #
            # TODO: SEARCH ALGORITHM INTEGRATION
            # Replace this direct destination with the search algorithm's
            # upcoming waypoints when that algorithm is integrated.
            upcoming_waypoints = [
                Point3(
                    destination[0],
                    destination[1],
                    destination[2]
                )
            ]

        if not upcoming_waypoints:
            if self.route_active:
                self.route_active = False
                self.active = False
                self.app.drone_is_done = True
            else:
                self.app.drone.update(dt, destination, self.speed)
            return

        detections = self.get_detected_objects(upcoming_waypoints)
        self.obstacle_info = self.extract_obstacle_info(detections)
        self.report_person_detections(detections)
        obstacle_detections = self.get_obstacle_detections(detections)
        if obstacle_detections:
            first_obstacle = obstacle_detections[0]
            direction = first_obstacle["direction"]
        else:
            direction = upcoming_waypoints[0] - drone_pos

        if direction.length() > 0:
            direction.normalize()
            self.visual_direction = Vec3(direction)

        self.update_visual(
            drone_pos,
            self.visual_direction,
            len(obstacle_detections) > 0
        )

        if obstacle_detections:
            first_obstacle = obstacle_detections[0]
            target = Point3(upcoming_waypoints[0])
            self.start_avoidance(first_obstacle, target)
            if self.avoidance_active:
                self.update_avoidance(dt)
                return
            if self.avoidance_blocked:
                return
            # If the sensor detected nearby obstacles but the physical drone
            # can still safely follow the original path, normal movement continues.

        self.avoidance_blocked = False
        if self.route_active:
            self.update_route(dt)
        else:
            self.app.drone.update(dt, destination, self.speed)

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