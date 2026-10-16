from panda3d.core import LineSegs, Point3


class LidarController:
    def __init__(self, app, speed):
        self.app = app
        self.speed = speed
        self.active = False
        self.phase = "idle"
        self.avoid_forward_distance = 10.0
        self.avoid_side_distance = 5.0
        self.avoid_start_y = None
        self.avoid_forward_start_x = None
        self.avoid_obstacle = None
        self.start_pos = None
        self.turnaround_x = None
        self.direction = 1
        self.range = 4.0
        self.width = 1.5
        self.height = 2.0
        self.visual = None
        self.obstacle_offsets = [Point3(15, -1, 0), Point3(35, -1, 0)]
        self.obstacles = []

        for obstacle_pos in self.obstacle_offsets:
            obstacle = self.app.loader.loadModel("models/box")
            obstacle.reparentTo(self.app.render)
            obstacle.setScale(2.75, 1.5, 1.5)
            obstacle.setColor(1, 0, 0, 1)
            self.obstacles.append(obstacle)

    def update_visual(self, pos, obstacle_detected):
        if self.visual is not None:
            self.visual.removeNode()

        lines = LineSegs()
        lines.setColor(1, 0, 0, 1) if obstacle_detected else lines.setColor(0, 1, 0, 1)
        lines.setThickness(3)
        x0 = pos.x
        x1 = pos.x + self.direction * self.range
        y0 = pos.y - self.width
        y1 = pos.y + self.width
        z0 = pos.z - self.height / 2
        z1 = pos.z + self.height / 2

        for x in (x0, x1):
            lines.moveTo(x, y0, z0)
            lines.drawTo(x, y1, z0)
            lines.drawTo(x, y1, z1)
            lines.drawTo(x, y0, z1)
            lines.drawTo(x, y0, z0)

        for y, z in [(y0, z0), (y1, z0), (y1, z1), (y0, z1)]:
            lines.moveTo(x0, y, z)
            lines.drawTo(x1, y, z)

        self.visual = self.app.render.attachNewNode(lines.create())

    def get_bounds(self, pos):
        x1 = pos.x
        x2 = pos.x + self.direction * self.range
        return {
            "min_x": min(x1, x2), "max_x": max(x1, x2),
            "min_y": pos.y - self.width, "max_y": pos.y + self.width,
            "min_z": pos.z - self.height / 2, "max_z": pos.z + self.height / 2
        }

    def _overlaps(self, obstacle, bounds):
        result = obstacle.getTightBounds(self.app.render)
        if result is None:
            return False
        obstacle_min, obstacle_max = result
        return (
            obstacle_max.x >= bounds["min_x"] and obstacle_min.x <= bounds["max_x"]
            and obstacle_max.y >= bounds["min_y"] and obstacle_min.y <= bounds["max_y"]
            and obstacle_max.z >= bounds["min_z"] and obstacle_min.z <= bounds["max_z"]
        )

    def update_flight(self, dt):
        pos = self.app.drone.node.getPos()

        if self.phase == "outbound":
            if pos.x >= self.turnaround_x:
                self.app.drone.node.setX(self.turnaround_x)
                self.direction = -1
                self.app.drone.node.setH(self.app.drone.node.getH() + 180)
                self.phase = "returning"
                print("LIDAR: Reached turnaround point.")
                print("LIDAR: Turning 180 degrees.")
                print("LIDAR: Returning toward start.")
                return
            self.perform_scan()
            if self.phase != "outbound":
                return
            self.app.drone.node.setX(min(pos.x + self.speed * dt, self.turnaround_x))

        elif self.phase == "returning":
            target_x = self.start_pos.x
            if pos.x <= target_x:
                self.app.drone.node.setX(target_x)
                self.active = False
                self.phase = "idle"
                self.app.drone_is_done = True
                if self.visual is not None:
                    self.visual.removeNode()
                    self.visual = None
                print("LIDAR flight complete. Drone returned to start.")
                return
            self.perform_scan()
            if self.phase != "returning":
                return
            self.app.drone.node.setX(max(pos.x - self.speed * dt, target_x))

        elif self.phase == "avoiding_left":
            self.update_lidar_position()
            side_direction = -self.direction
            self.app.drone.node.setY(pos.y + side_direction * self.speed * dt)
            if abs(self.app.drone.node.getY() - self.avoid_start_y) >= self.avoid_side_distance:
                self.app.drone.node.setY(self.avoid_start_y + side_direction * self.avoid_side_distance)
                self.avoid_forward_start_x = self.app.drone.node.getX()
                self.phase = "avoiding_forward"
                print("LIDAR: Side distance reached.")
                print("LIDAR: Moving forward past obstacle.")

        elif self.phase == "avoiding_forward":
            self.update_lidar_position()
            self.app.drone.node.setX(pos.x + self.direction * self.speed * dt)
            if abs(self.app.drone.node.getX() - self.avoid_forward_start_x) >= self.avoid_forward_distance:
                self.phase = "avoiding_right"
                print("LIDAR: Forward distance reached.")
                print("LIDAR: Moving right back onto path.")

        elif self.phase == "avoiding_right":
            self.update_lidar_position()
            side_direction = self.direction
            new_y = pos.y + side_direction * self.speed * dt
            new_y = min(new_y, self.avoid_start_y) if side_direction > 0 else max(new_y, self.avoid_start_y)
            self.app.drone.node.setY(new_y)
            if new_y == self.avoid_start_y:
                self.phase = "outbound" if self.direction > 0 else "returning"
                print("LIDAR: Back on original path.")
                print("LIDAR: Continuing flight.")

    def activate(self):
        if not self.app.drone_is_done:
            print("Drone is still moving. LIDAR unavailable.")
            return
        if self.active:
            print("LIDAR flight is already active.")
            return
        self.start_pos = self.app.drone.node.getPos()
        self.turnaround_x = self.start_pos.x + 50
        self.direction = 1
        self.active = True
        self.phase = "outbound"
        self.app.drone_is_done = False
        print("LIDAR flight started: flying +50 on the x-axis.")

    def update_lidar_position(self):
        drone_pos = self.app.drone.node.getPos()

        # Check whether any obstacle overlaps the current LIDAR zone.
        bounds = self.get_bounds(drone_pos)

        obstacle_detected = any(
            self._overlaps(obstacle, bounds)
            for obstacle in self.obstacles
        )

        # Redraw the zone at the drone's current position.
        self.update_visual(drone_pos, obstacle_detected)

    def perform_scan(self):
        drone_pos = self.app.drone.node.getPos()
        bounds = self.get_bounds(drone_pos)
        detected_obstacles = [
            i for i, obstacle in enumerate(self.obstacles)
            if self._overlaps(obstacle, bounds)
        ]
        self.update_visual(drone_pos, bool(detected_obstacles))

        if detected_obstacles and self.phase in ("outbound", "returning"):
            self.avoid_obstacle = detected_obstacles[0]
            self.avoid_start_y = drone_pos.y
            self.phase = "avoiding_left"
            print(f"LIDAR: Obstacle {self.avoid_obstacle + 1} detected.")
            print("LIDAR: Stopping forward movement.")
            print("LIDAR: Moving left.")

        if detected_obstacles:
            print(f"LIDAR: {len(detected_obstacles)} obstacle(s) detected!")
            for i in detected_obstacles:
                print(f"  Obstacle {i + 1}: {self.obstacles[i].getPos()}")
        else:
            print("LIDAR: No obstacles detected.")

    def update_obstacles(self):
        drone_pos = self.app.drone.node.getPos()
        for i, obstacle in enumerate(self.obstacles):
            relative_pos = self.obstacle_offsets[i]
            obstacle.setPos(drone_pos.x + relative_pos.x, drone_pos.y + relative_pos.y, drone_pos.z + relative_pos.z)
