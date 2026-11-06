"""Waypoint route following and the per-frame navigation orchestrator."""
from panda3d.core import Point3, Vec3
from flight.movement import move_toward


class NavigationController:
    """Owns route state, navigation state, and the per-frame orchestration.

    Depends on two external objects wired after construction:
        self.sensing — LidarController (for scanning and visuals)
        self.planner — AvoidancePlanner (for obstacle avoidance)
    """

    def __init__(self, drone, app, speed, scan_interval, manual_stop_distance):
        self.drone = drone
        self.app = app
        self.speed = speed
        self.scan_interval = scan_interval
        self.manual_stop_distance = manual_stop_distance

        self.route = []
        self.route_index = 1
        self.route_active = False

        self.scan_elapsed = scan_interval
        self.manual_movement_blocked = False
        self.obstacle_info = []

        # Wired after construction to break the circular dependency
        # between LidarController, NavigationController, and AvoidancePlanner.
        self.sensing = None
        self.planner = None

    # ------------------------------------------------------------------
    # ROUTE API
    # ------------------------------------------------------------------

    def set_route(self, waypoints):
        self.route = [Point3(self.drone.node.getPos())]
        for wp in waypoints:
            if isinstance(wp, (list, tuple)):
                self.route.append(Point3(wp[0], wp[1], wp[2]))
            else:
                self.route.append(Point3(wp))
        self.route_index = 1
        self.route_active = True
        print("LIDAR: Search trajectory received.")

    def clear_route(self):
        self.route = []
        self.route_index = 1
        self.route_active = False

    def update_route(self, dt):
        if self.route_index >= len(self.route):
            self.route_active = False
            return True
        target = self.route[self.route_index]
        reached = move_toward(self.drone, target, self.speed, dt)
        if reached:
            self.route_index += 1
        return False

    # ------------------------------------------------------------------
    # PER-FRAME ORCHESTRATION
    # ------------------------------------------------------------------

    def tick(self, dt, destination):
        """Main navigation update.

        Manual control, avoidance, route following, and autonomous movement.
        Person detection is NOT here — it runs in LidarController.update.
        """
        drone = self.drone
        render = self.app.render
        is_user_controlling = any(drone._keys.values())

        if is_user_controlling and not self.route_active:
            drone.update_heading(dt)

        drone_pos = Point3(drone.node.getPos(render))

        # ----------------------------------------------------------
        # DESTINATION CHANGE
        # ----------------------------------------------------------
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

        # ----------------------------------------------------------
        # MANUAL CONTROL
        # ----------------------------------------------------------
        if is_user_controlling and not self.route_active:
            if self.planner.avoidance_active:
                self.planner.cancel_avoidance_for_manual()

            movement = drone.get_movement_delta(dt, destination, self.speed)

            if movement.length() < 0.000001:
                self.obstacle_info = []
                self.manual_movement_blocked = False
                self.scan_elapsed = self.scan_interval
                self.sensing.update_heading_visual(dt, False)
                return

            self.scan_elapsed += dt
            if self.scan_elapsed >= self.scan_interval:
                self.scan_elapsed = 0.0
                obstacle_detections = self.sensing.scan_manual_movement(
                    drone_pos, movement
                )
                self.obstacle_info = self.sensing.extract_obstacle_info(
                    obstacle_detections
                )
                self.manual_movement_blocked = False
                for detection in obstacle_detections:
                    if detection.distance <= self.manual_stop_distance:
                        self.manual_movement_blocked = True
                        break
            else:
                self.sensing.update_heading_visual(
                    dt, self.manual_movement_blocked
                )

            if not self.manual_movement_blocked:
                drone.apply_movement(movement)
            return

        # ----------------------------------------------------------
        # DESTINATION BLOCKED
        # ----------------------------------------------------------
        if (
            self.planner.destination_blocked_obstacle is not None
            and not self.route_active
        ):
            self.obstacle_info = []
            self.sensing.update_heading_visual(
                dt, True, self.planner.trip_destination
            )
            return

        # ----------------------------------------------------------
        # AUTONOMOUS AVOIDANCE
        # ----------------------------------------------------------
        if self.planner.avoidance_active:
            self.planner.avoidance_scan_elapsed += dt
            if (
                self.planner.avoidance_index
                < len(self.planner.avoidance_waypoints)
                and self.planner.avoidance_scan_elapsed >= self.scan_interval
            ):
                self.planner.avoidance_scan_elapsed = 0.0
                current_waypoint = self.planner.avoidance_waypoints[
                    self.planner.avoidance_index
                ]
                detections = self.sensing.get_detected_objects([current_waypoint])
                obstacle_detections = self.sensing.get_obstacle_detections(detections)
                if obstacle_detections:
                    current_pos = Point3(drone.node.getPos(render))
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
                        self.sensing.update_heading_visual(dt, True)
                        return
            self.planner.update_avoidance(dt)
            self.sensing.update_heading_visual(dt, False)
            return

        # ----------------------------------------------------------
        # DETERMINE AUTONOMOUS TARGET
        # ----------------------------------------------------------
        if self.route_active:
            if self.route_index >= len(self.route):
                self.route_active = False
                self.app.drone_is_done = True
                self.obstacle_info = []
                self.sensing.update_heading_visual(dt, False)
                return
            upcoming_waypoints = self.route[self.route_index:]
            target = Point3(upcoming_waypoints[0])
        else:
            if destination is None:
                self.obstacle_info = []
                self.sensing.update_heading_visual(dt, False)
                return
            target = Point3(destination[0], destination[1], destination[2])
            if self.planner.trip_destination is None or (
                target - self.planner.trip_destination
            ).length() >= 0.001:
                self.planner.trip_destination = Point3(target)
                self.planner.reset_for_new_destination()
                self.app.drone_is_done = False
            upcoming_waypoints = [target]

        is_facing_target = drone.update_heading(dt, target)
        if not is_facing_target:
            self.obstacle_info = []
            self.scan_elapsed = self.scan_interval
            self.sensing.update_heading_visual(dt, False, target)
            return

        movement = drone.get_movement_delta(dt, target, self.speed)
        if movement.length() < 0.000001:
            self.obstacle_info = []
            self.sensing.update_heading_visual(dt, False, target)
            return

        # ----------------------------------------------------------
        # AUTONOMOUS MOVEMENT: SCAN THEN TRANSLATE
        # ----------------------------------------------------------
        self.scan_elapsed += dt
        if self.scan_elapsed < self.scan_interval:
            if self.planner.avoidance_blocked:
                return
            drone.apply_movement(movement)
            if self.route_active:
                new_pos = Point3(drone.node.getPos(render))
                if (target - new_pos).length() < 0.1:
                    drone.node.setPos(target)
                    self.route_index += 1
            self.sensing.update_heading_visual(dt, False, target)
            return

        self.scan_elapsed = 0.0
        detections = self.sensing.get_detected_objects(upcoming_waypoints)
        obstacle_detections = self.sensing.get_obstacle_detections(detections)
        self.obstacle_info = self.sensing.extract_obstacle_info(obstacle_detections)
        self.planner.remember_obstacles(obstacle_detections)

        facing_direction = Vec3(target) - drone_pos
        if facing_direction.length() == 0:
            facing_direction = drone.get_forward_direction()
        self.sensing.update_visual(
            drone_pos, Vec3(facing_direction), len(obstacle_detections) > 0
        )
        self.sensing.lidar_visual.visual_elapsed = 0.0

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
            new_pos = Point3(drone.node.getPos(render))
            if (target - new_pos).length() < 0.1:
                drone.node.setPos(target)
                self.route_index += 1
