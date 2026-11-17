
from __future__ import annotations
from panda3d.core import (
    Point3, Vec3, NodePath, BitMask32,
    CollisionNode, CollisionSegment,
    CollisionTraverser, CollisionHandlerQueue,
)
from dataclasses import dataclass, field
from world.collision_masks import (
    LIDAR_COLLISION_MASK,
)
from app.config import SENSOR_RANGE
from flight.avoidance import AvoidancePlanner
from flight.movement import move_toward
from flight.navigation import NavigationController
from sensing.helpers import get_object_bounds, get_obstacle_detections, extract_obstacle_info
import math


@dataclass(frozen=True)
class Detection:
    """A single sensor reading. Frozen — broadcast to multiple consumers."""
    object: NodePath
    object_type: str
    bounds: tuple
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
        self.range = SENSOR_RANGE
        # Side-to-side ray coverage includes lanes beyond the drone's footprint.
        self.width = 2.5
        self.height = 2.0
        # Five sideways positions and three heights create fifteen path rays.
        self.side_ray_count = 5

        self.height_offsets = (-self.height / 2, 0, self.height / 2)

        self.last_detections: list[Detection] = []
        self.last_scan_direction = Vec3(0, 1, 0)

        # LIDAR does not need to scan every rendered frame.
        self.scan_interval = 0.10

        # Manual movement is stopped when an obstacle is this close.
        self.manual_stop_distance = max(2.5, self.speed * self.scan_interval * 2.0)

        # Extra distance between the drone's physical bounds and an obstacle.
        self.clearance_margin = 0.25

        self.avoidance_speed = speed
        self.lookahead_distance = self.range
        self.drone_clearance = 0.5
        self.path_corner_offset = 0.05

        # Navigation state
        self.navigation = NavigationController(
            drone=self.app.drone,
            app=self.app,
            speed=self.avoidance_speed,
            scan_interval=self.scan_interval,
            manual_stop_distance=self.manual_stop_distance,
        )

        # Avoidance state — now owned by AvoidancePlanner
        self.planner = AvoidancePlanner(
            app=self.app,
            events=self.app.events,
            navigation=self.navigation,
            speed=speed,
            scan_interval=self.scan_interval,
            clearance_margin=self.clearance_margin,
            lookahead_distance=self.lookahead_distance,
            path_corner_offset=self.path_corner_offset,
            drone_clearance=self.drone_clearance,
        )

        self.navigation.sensing = self
        self.navigation.planner = self.planner

        # Setup the collision segments used to sense objects in the scene.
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
        self.collision_traverser.addCollider(
            self.collision_segment_np,
            self.collision_queue
        )

    def set_detection_range(self, distance):
        """Update the LIDAR range and synchronize the avoidance planner."""
        if distance <= 0:
            raise ValueError("Detection range must be greater than zero.")

        self.range = distance
        self.lookahead_distance = distance
        self.planner.lookahead_distance = distance

    @property
    def avoidance_active(self):
        """Backward-compat property for main.py; delegates to the planner."""
        return self.planner.avoidance_active

    @property
    def route_active(self):
        return self.navigation.route_active

    @property
    def route(self):
        return self.navigation.route

    @property
    def route_index(self):
        return self.navigation.route_index

    # ------------------------------------------------------------------
    # OBJECT BOUNDS AND GEOMETRY
    # ------------------------------------------------------------------

    def get_object_bounds(self, obstacle):
        if obstacle.hasPythonTag("lidar_bounds"):
            minimum, maximum = obstacle.getPythonTag("lidar_bounds")
            return Point3(minimum), Point3(maximum)
        return get_object_bounds(self.app.render, obstacle)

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
        segments = self.get_upcoming_segments(waypoints)
        if segments:
            start, end, _ = segments[0]
            d = end - start
            if d.length() > 0.001:
                self.last_scan_direction = d.normalized()

        detections = []
        for start, end, path_distance in segments:
            direction = end - start
            segment_length = direction.length()
            if segment_length == 0:
                continue
            direction.normalize()

            side = Vec3(-direction.y, direction.x, 0)
            if side.length() == 0:
                side = Vec3(1, 0, 0)
            else:
                side.normalize()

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

            self.collision_queue.clearEntries()
            self.collision_traverser.traverse(self.app.render)

            for i in range(self.collision_queue.getNumEntries()):
                entry = self.collision_queue.getEntry(i)

                hit_ray = entry.getFrom()
                ray_index = -1
                for index, ray_solid in enumerate(self.ray_solids):
                    if hit_ray == ray_solid:
                        ray_index = index
                        break

                if ray_index == -1:
                    continue

                hit_node = entry.getIntoNodePath()
                object_type = hit_node.getNetTag("object_type")
                if object_type == "":
                    continue

                if not hit_node.hasPythonTag("lidar_object"):
                    continue
                hit_object = hit_node.getPythonTag("lidar_object")

                if not entry.hasSurfacePoint():
                    continue
                hit_position = entry.getSurfacePoint(self.app.render)
                ray_origin = ray_origins[ray_index]
                hit_distance = (hit_position - ray_origin).length()

                if hit_distance > segment_length:
                    continue

                total_distance = path_distance + hit_distance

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

        detections.sort(key=self.get_distance)
        self.last_detections = detections
        return detections

    @property
    def last_scan_had_obstacle(self):
        return bool(get_obstacle_detections(self.last_detections))

    def get_distance(self, detection):
        return detection.distance

    # ------------------------------------------------------------------
    # PERSON DETECTION REPORTING
    # ------------------------------------------------------------------
    # TODO: This section may be deprecated.
    def scan_for_person(self) -> Detection | None:
        drone = self.app.drone
        origin = Point3(drone.node.getPos(self.app.render))
        origin.z += getattr(self.app, "drone_bottom_offset", 0.0)

        direction, sensor_range = self.update_person_cone_pose(origin)

        person = self.person_model
        if person is None:
            return None

        person_center = Point3(person.getPos(self.app.render))
        to_person = person_center - origin
        distance = to_person.length()
        person_radius = 2.0

        if distance == 0 or distance > sensor_range + person_radius:
            return None

        heading = math.radians(drone.node.getH(self.app.render))
        forward = Vec3(-math.sin(heading), math.cos(heading), 0)

        angle = math.radians(45.0)
        cone_center_dir = forward * math.cos(angle) + Vec3(0, 0, -math.sin(angle))

        to_person_normalized = Vec3(to_person)
        to_person_normalized.normalize()

        cos_angle = cone_center_dir.dot(to_person_normalized)
        angle_to_person = math.degrees(math.acos(max(-1.0, min(1.0, cos_angle))))

        angle_margin = math.degrees(math.atan2(person_radius, max(distance, 0.001)))

        if angle_to_person > 20.0 + angle_margin:
            return None

        print(f"[LIDAR] SUCCESS! Missing Person detected at distance {distance:.1f}m!")
        return Detection(
            object=person,
            object_type="person",
            position=Point3(person.getPos(self.app.render)),
            bounds=self.get_object_bounds(person),
            distance=distance,
        )

    def get_person_sensor_range(self, origin):
        """Return the current LIDAR sensor range."""
        return self.range

    def update_person_cone_pose(self, origin, direction=None):
        if direction is None:
            heading = math.radians(self.app.drone.node.getH(self.app.render))
            forward = Vec3(-math.sin(heading), math.cos(heading), 0)
            direction = (
                forward * math.cos(math.radians(45.0))
                + Vec3(0, 0, -math.sin(math.radians(45.0)))
            )
        sensor_range = self.get_person_sensor_range(origin)
        scale = 1.0

        self.person_broadphase_np.setPos(self.app.render, origin)
        self.person_broadphase_np.lookAt(self.app.render, origin + direction)
        self.person_broadphase_np.setScale(scale)

        if self.person_cone_visual is not None:
            self.person_cone_visual.set_pose(origin, direction, sensor_range)

        return direction, sensor_range

    def update_person_detector(self, dt):
        self.person_scan_elapsed += dt
        if self.person_scan_elapsed < self.person_scan_interval:
            return None
        self.person_scan_elapsed = 0.0
        return self.scan_for_person()

    def get_obstacle_detections(self, detections):
        return get_obstacle_detections(detections)

    def extract_obstacle_info(self, detections):
        return extract_obstacle_info(detections)

    # ------------------------------------------------------------------
    # DRONE MOVEMENT AND NAVIGATION
    # ------------------------------------------------------------------

    def scan_manual_movement(self, drone_pos, movement):
        direction = Vec3(movement)
        if direction.length() == 0:
            return []
        direction.normalize()

        scan_target = Point3(drone_pos + direction * self.lookahead_distance)
        detections = self.get_detected_objects([scan_target])

        obstacle_detections = self.get_obstacle_detections(detections)

        facing_direction = self.app.drone.get_forward_direction()
        return obstacle_detections

    def update(self, dt, destination):
        """Delegate navigation to NavigationController.

        Person detection has moved to sensing/camera_sensor.py.
        """
        self.navigation.tick(dt, destination)
