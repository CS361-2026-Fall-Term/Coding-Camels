"""Obstacle avoidance: visibility-graph path planning + maneuver execution."""
import math
from panda3d.core import Point3, Vec3
from app.events import TreeOverflightRequired
from flight.movement import move_toward
from sensing.helpers import get_object_bounds

TREE_OVERFLIGHT_EXTRA_CLEARANCE = 5.0


def calculate_overflight_height(
    obstacle_top_z,
    drone_half_height,
    clearance_margin,
    path_corner_offset,
    minimum_center_z,
):
    """Calculate a safe center height for flying above an obstacle."""
    obstacle_safe_height = (
        obstacle_top_z
        + drone_half_height
        + clearance_margin
        + path_corner_offset
    )

    return max(minimum_center_z, obstacle_safe_height)

class AvoidancePlanner:
    """Owns avoidance state and plans safe paths around obstacles.

    Takes `app` for now (matching the current in-LidarController pattern) so
    the extraction is behavior-preserving. A later refactor can pass explicit
    dependencies instead.
    """

    def __init__(self, app, events, navigation, speed, scan_interval,
                 clearance_margin, lookahead_distance, path_corner_offset,
                 drone_clearance):
        self.app = app
        self.events = events
        self.navigation = navigation
        self.speed = speed
        self.scan_interval = scan_interval
        self.avoidance_speed = speed
        self.clearance_margin = clearance_margin
        self.lookahead_distance = lookahead_distance
        self.path_corner_offset = path_corner_offset
        self.drone_clearance = drone_clearance

        # Avoidance state
        self.active = False
        self.avoidance_active = False
        self.avoidance_blocked = False
        self.avoidance_waypoints = []
        self.avoidance_index = 0
        self.avoidance_scan_elapsed = 0.0
        self.avoidance_target = None
        self.avoid_obstacle = None
        self.destination_blocked_obstacle = None
        self.trip_destination = None
        self.known_obstacles = {}
        self.avoidance_obstacles = set()
        self.collision_clearance = {}

    # ------------------------------------------------------------------
    # RESET (called by LidarController when destination changes)
    # ------------------------------------------------------------------

    def reset_for_new_destination(self):
        self.avoidance_active = False
        self.avoidance_waypoints = []
        self.avoidance_index = 0
        self.avoidance_target = None
        self.avoidance_blocked = False
        self.destination_blocked_obstacle = None
        self.avoidance_obstacles.clear()

    def cancel_avoidance_for_manual(self):
        """Cancel any active avoidance when the user takes manual control."""
        self.avoidance_active = False
        self.avoidance_waypoints = []
        self.avoidance_index = 0
        self.avoid_obstacle = None
        self.avoidance_target = None
        self.avoidance_blocked = False
        self.avoidance_obstacles.clear()

    # ------------------------------------------------------------------
    # PATH PLANNING (pure geometry, but uses self config)
    # ------------------------------------------------------------------

    def get_drone_half_dimensions(self):
        result = self.app.drone.node.getTightBounds(self.app.render)
        if result is None:
            return (self.drone_clearance, self.drone_clearance, self.drone_clearance)
        drone_min, drone_max = result
        half_x = (drone_max.x - drone_min.x) / 2
        half_y = (drone_max.y - drone_min.y) / 2
        half_z = (drone_max.z - drone_min.z) / 2
        return half_x, half_y, half_z

    def get_drone_horizontal_clearance_radius(self):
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

    def expand_bounds(self, bounds, amount_x, amount_y, amount_z):
        obstacle_min, obstacle_max = bounds
        return (
            Point3(obstacle_min.x - amount_x, obstacle_min.y - amount_y,
                   obstacle_min.z - amount_z),
            Point3(obstacle_max.x + amount_x, obstacle_max.y + amount_y,
                   obstacle_max.z + amount_z),
        )

    def segment_intersects_box(self, start, end, bounds):
        box_min, box_max = bounds
        direction = end - start
        entry_parameter = 0.0
        exit_parameter = 1.0
        axes = [
            (start.x, direction.x, box_min.x, box_max.x),
            (start.y, direction.y, box_min.y, box_max.y),
            (start.z, direction.z, box_min.z, box_max.z),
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

    def get_expanded_obstacle_rectangles(self, obstacle_detections):
        drone_bounds = self.app.drone.node.getTightBounds(self.app.render)
        if drone_bounds is None:
            return []
        drone_min, drone_max = drone_bounds
        _, _, half_z = self.get_drone_half_dimensions()
        horizontal_radius = self.get_drone_horizontal_clearance_radius()
        rectangles = []
        for detection in obstacle_detections:
            obstacle_min, obstacle_max = detection.bounds
            extra_clearance = self.collision_clearance.get(detection.object, 0.0)
            if obstacle_max.z + self.clearance_margin < drone_min.z:
                continue
            if obstacle_min.z - self.clearance_margin > drone_max.z:
                continue
            horizontal_margin = self.clearance_margin + extra_clearance
            rectangles.append((
                obstacle_min.x - horizontal_radius - horizontal_margin,
                obstacle_max.x + horizontal_radius + horizontal_margin,
                obstacle_min.y - horizontal_radius - horizontal_margin,
                obstacle_max.y + horizontal_radius + horizontal_margin,
            ))
        return rectangles

    def point_inside_rectangle(self, point, rectangle):
        min_x, max_x, min_y, max_y = rectangle
        return (min_x < point.x < max_x and min_y < point.y < max_y)

    def segment_intersects_rectangle(self, start, end, rectangle):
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
                (max_y - start.y, "y", 1),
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
            (start.y, dy, min_y, max_y),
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
        for rectangle in rectangles:
            if self.segment_intersects_rectangle(start, end, rectangle):
                return False
        return True

    def create_avoidance_path(self, start, goal, rectangles):
        start = Point3(start)
        goal = Point3(goal)
        horizontal_goal = Point3(goal.x, goal.y, start.z)
        nodes = [Point3(start), Point3(horizontal_goal)]
        for rectangle in rectangles:
            min_x, max_x, min_y, max_y = rectangle
            offset = self.path_corner_offset
            corners = [
                Point3(min_x - offset, min_y - offset, start.z),
                Point3(min_x - offset, max_y + offset, start.z),
                Point3(max_x + offset, min_y - offset, start.z),
                Point3(max_x + offset, max_y + offset, start.z),
            ]
            for corner in corners:
                blocked = False
                for other_rectangle in rectangles:
                    if self.point_inside_rectangle(corner, other_rectangle):
                        blocked = True
                        break
                if blocked:
                    continue
                duplicate = False
                for existing_node in nodes:
                    if (corner - existing_node).length() < 0.01:
                        duplicate = True
                        break
                if not duplicate:
                    nodes.append(corner)
        graph = [[] for _ in nodes]
        for i in range(len(nodes)):
            for j in range(i + 1, len(nodes)):
                if self.segment_is_clear(nodes[i], nodes[j], rectangles):
                    distance = (nodes[j] - nodes[i]).length()
                    graph[i].append((j, distance))
                    graph[j].append((i, distance))
        distances = [math.inf] * len(nodes)
        previous = [None] * len(nodes)
        visited = [False] * len(nodes)
        distances[0] = 0.0
        for _ in range(len(nodes)):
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
        if distances[1] == math.inf:
            return []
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
        path = [Point3(nodes[index]) for index in path_indices[1:]]
        if abs(goal.z - start.z) > 0.001:
            path.append(Point3(goal))
        return path

    def path_is_clear_3d(self, waypoints, obstacle_detections):
        _, _, half_z = self.get_drone_half_dimensions()
        horizontal_radius = self.get_drone_horizontal_clearance_radius()
        for detection in obstacle_detections:
            bounds = detection.bounds
            horizontal_clearance = (
                horizontal_radius
                + self.clearance_margin
                + self.collision_clearance.get(detection.object, 0.0)
            )
            expanded_bounds = self.expand_bounds(
                bounds, horizontal_clearance, horizontal_clearance,
                half_z + self.clearance_margin
            )
            for i in range(len(waypoints) - 1):
                if self.segment_intersects_box(
                    waypoints[i], waypoints[i + 1], expanded_bounds
                ):
                    return False
        return True

    def get_overflight_center_z(self, obstacle_detections, minimum_center_z):
        _, _, half_z = self.get_drone_half_dimensions()
        highest_obstacle = max(
            detection.bounds[1].z
            for detection in obstacle_detections
        )
        overflight_clearance = self.clearance_margin
        if any(
            detection.object_type == "tree"
            for detection in obstacle_detections
        ):
            overflight_clearance += TREE_OVERFLIGHT_EXTRA_CLEARANCE
        return calculate_overflight_height(
            obstacle_top_z=highest_obstacle,
            drone_half_height=half_z,
            clearance_margin=overflight_clearance,
            path_corner_offset=self.path_corner_offset,
            minimum_center_z=minimum_center_z,
        )

    def raise_waypoint_for_tree(self, detection):
        if detection.object_type != "tree" or self.navigation.route_active:
            return None
        waypoint = self.app.drone.current_waypoint
        if waypoint is None:
            return None

        minimum_center_z = max(
            waypoint.z, self.app.drone.position.z,
        )
        safe_center_z = self.get_overflight_center_z(
            [detection], minimum_center_z,
        )
        self.events.emit(TreeOverflightRequired(safe_center_z))
        target = Point3(waypoint)
        target.z = max(target.z, safe_center_z)
        self.trip_destination = Point3(target)
        return target

    def create_above_avoidance_path(self, start, goal, obstacle_detections):
        """Create a path that safely flies above detected obstacles."""
        if not obstacle_detections:
            return []

        minimum_center_z = max(start.z, goal.z)
        above_height = self.get_overflight_center_z(
            obstacle_detections, minimum_center_z,
        )

        path = [
            Point3(start.x, start.y, above_height),
            Point3(goal.x, goal.y, above_height),
            Point3(goal),
        ]

        full_path = [Point3(start)] + path

        if self.path_is_clear_3d(full_path, obstacle_detections):
            return path

        return []

    def _choose_avoidance_path(self, start, goal, obstacle_detections, rectangles):
        if any(detection.object_type == "tree" for detection in obstacle_detections):
            path = self.create_above_avoidance_path(
                start, goal, obstacle_detections,
            )
            if path:
                return path

        path = self.create_avoidance_path(start, goal, rectangles)
        if path:
            return path
        return self.create_above_avoidance_path(
            start, goal, obstacle_detections,
        )


    def create_local_avoidance_path(self, start, target, rectangles, detection):
        direction = Point3(target) - Point3(start)
        direction.z = 0
        if direction.length() < 0.000001:
            return []
        direction.normalize()
        obstacle_min, obstacle_max = detection.bounds
        obstacle_radius = max(
            (obstacle_max.x - obstacle_min.x) / 2,
            (obstacle_max.y - obstacle_min.y) / 2,
        )
        distance = min(
            self.lookahead_distance,
            max(4.0, detection.distance + obstacle_radius
                + self.clearance_margin + self.path_corner_offset + 1.0),
        )
        local_goal = Point3(start) + direction * distance
        local_goal.z = start.z
        return self.create_avoidance_path(start, local_goal, rectangles)

    # ------------------------------------------------------------------
    # OBSTACLE MEMORY
    # ------------------------------------------------------------------

    def remember_obstacles(self, detections):
        for detection in detections:
            self.known_obstacles[detection.object] = detection

    def get_unplanned_obstacles(self, detections):
        """Return detections not accounted for by the active avoidance path."""
        return [
            detection for detection in detections
            if detection.object not in self.avoidance_obstacles
        ]

    def get_known_obstacles(self):
        return list(self.known_obstacles.values())

    def get_destination_blocking_obstacle(self, destination, obstacles):
        horizontal_radius = self.get_drone_horizontal_clearance_radius()
        _, _, half_z = self.get_drone_half_dimensions()
        candidates = {detection.object: detection for detection in obstacles}
        for detection in candidates.values():
            extra_clearance = self.collision_clearance.get(detection.object, 0.0)
            horizontal_clearance = (
                horizontal_radius + self.clearance_margin + extra_clearance
            )
            expanded_min, expanded_max = self.expand_bounds(
                detection.bounds, horizontal_clearance, horizontal_clearance,
                half_z + self.clearance_margin,
            )
            if (
                expanded_min.x <= destination.x <= expanded_max.x
                and expanded_min.y <= destination.y <= expanded_max.y
                and expanded_min.z <= destination.z <= expanded_max.z
            ):
                return detection
        return None

    # ------------------------------------------------------------------
    # PUBLIC ENTRY POINTS
    # ------------------------------------------------------------------

    def stop_for_blocked_destination(self, detection, destination):
        obstacle = detection.object
        self.avoidance_active = False
        self.avoidance_waypoints = []
        self.avoidance_index = 0
        self.avoidance_target = None
        self.avoid_obstacle = obstacle
        self.avoidance_blocked = True
        self.destination_blocked_obstacle = obstacle
        self.app.drone_is_done = False
        print(
            "LIDAR: Unable to reach destination "
            f"({destination.x:.2f}, {destination.y:.2f}, {destination.z:.2f}); "
            f"it is occupied by obstacle '{obstacle.getName()}'. Enter a new destination."
        )

    def start_avoidance(self, detection, target, obstacle_detections):
        current_pos = Point3(self.app.drone.node.getPos())
        target = Point3(target)
        horizontal_target = Point3(target.x, target.y, current_pos.z)
        self.remember_obstacles(obstacle_detections)
        known_obstacles = self.get_known_obstacles()
        rectangles = self.get_expanded_obstacle_rectangles(known_obstacles)
        if not self.navigation.route_active:
            destination_blocker = self.get_destination_blocking_obstacle(
                target, known_obstacles
            )
            if destination_blocker is not None:
                raised_target = self.raise_waypoint_for_tree(
                    destination_blocker
                )
                if raised_target is not None:
                    target = raised_target
                    horizontal_target = Point3(
                        target.x, target.y, current_pos.z,
                    )
                    destination_blocker = self.get_destination_blocking_obstacle(
                        target, known_obstacles
                    )
                if (
                    destination_blocker is not None
                    and self.destination_blocked_obstacle
                    != destination_blocker.object
                ):
                    self.stop_for_blocked_destination(destination_blocker, target)
                if destination_blocker is not None:
                    return False
        blocking_detection = None
        for candidate in known_obstacles:
            candidate_rectangles = self.get_expanded_obstacle_rectangles([candidate])
            if candidate_rectangles and not self.segment_is_clear(
                current_pos, horizontal_target, candidate_rectangles
            ):
                blocking_detection = candidate
                break
        if blocking_detection is None:
            self.avoidance_active = False
            self.avoidance_waypoints = []
            self.avoidance_index = 0
            self.avoidance_target = None
            self.avoidance_blocked = False
            self.avoidance_obstacles.clear()
            return False
        raised_target = self.raise_waypoint_for_tree(blocking_detection)
        if raised_target is not None:
            target = raised_target
        path = self._choose_avoidance_path(
            current_pos, target, known_obstacles, rectangles,
        )
        if not path:
            if not self.avoidance_blocked:
                print("LIDAR: No safe avoidance path found.")
            self.avoidance_active = False
            self.avoidance_waypoints = []
            self.avoidance_index = 0
            self.avoidance_blocked = True
            self.avoidance_obstacles.clear()
            return False
        self.avoidance_waypoints = path
        self.avoidance_index = 0
        self.avoidance_scan_elapsed = 0.0
        self.avoidance_target = Point3(target)
        self.avoid_obstacle = blocking_detection.object
        self.avoidance_obstacles = {
            obstacle.object for obstacle in known_obstacles
        }
        self.avoidance_active = True
        self.avoidance_blocked = False
        print("LIDAR: Obstacle detected.")
        print("LIDAR: Pausing original flight path.")
        print("LIDAR: Calculated a safe route past the obstacles.")
        return True

    def update_avoidance(self, dt):
        if not self.avoidance_active:
            return
        if self.avoidance_index >= len(self.avoidance_waypoints):
            self.avoidance_active = False
            self.avoidance_waypoints = []
            self.avoidance_index = 0
            self.avoid_obstacle = None
            self.avoidance_target = None
            self.avoidance_blocked = False
            self.avoidance_obstacles.clear()
            print("LIDAR: Obstacle cleared.")
            print("LIDAR: Resuming original flight path.")
            return

        target = self.avoidance_waypoints[self.avoidance_index]
        reached = move_toward(self.app.drone, target, self.avoidance_speed, dt)

        if reached:
            self.avoidance_index += 1
