import random
from world.collision_masks import add_lidar_collision_box
from world.obstacle_collision import safe_fraction
import math


class ObstacleManager:
    def __init__(self, app, obstacle_count=15):
        self.app = app
        self.obstacle_count = obstacle_count
        self.spawn_radius = 50.0
        self.obstacles = []

        self.spawn_obstacles()

    # ------------------------------------------------------------------
    # OBSTACLE SPAWNING
    # ------------------------------------------------------------------

    def spawn_obstacles(self):
        """
        Create randomly positioned rectangular obstacles around the drone.

        The obstacles are placed near the drone's starting position so they
        are available for testing the LIDAR system during the initial flight.
        Their positions remain fixed after they are spawned.
        """
        drone_pos = self.app.drone.node.getPos()

        for i in range(self.obstacle_count):
            obstacle = self.app.loader.loadModel("models/box")
            obstacle.reparentTo(self.app.render)
            obstacle.setScale(
                random.uniform(2.0, 4.0),
                random.uniform(1.0, 3.0),
                random.uniform(1.0, 2.5)
            )
            obstacle.setColor(1, 0, 0, 1)
            obstacle.setTag("object_type", "obstacle")
            obstacle.setName(f"obstacle_{i + 1}")
            obstacle.setPos(
                drone_pos.x + random.uniform(-self.spawn_radius, self.spawn_radius),
                drone_pos.y + random.uniform(-self.spawn_radius, self.spawn_radius),
                drone_pos.z
            )
            add_lidar_collision_box(obstacle)
            self.obstacles.append(obstacle)

    def expanded_boxes(self):
        lower, upper = self.app.drone.collision_bounds
        # A yaw-independent footprint keeps rotation from entering a box.
        radius = math.hypot(max(abs(lower.x), abs(upper.x)),
                            max(abs(lower.y), abs(upper.y))) * self.app.drone.SCALE
        bottom = lower.z * self.app.drone.SCALE
        top = upper.z * self.app.drone.SCALE
        margin = 0.05
        for obstacle in self.obstacles:
            yield obstacle, self.expanded_box(obstacle, radius, bottom, top, margin)

    def expanded_box(self, obstacle, radius=None, bottom=None, top=None, margin=0.05):
        """Return the conservative world-space collision box for one obstacle."""
        if radius is None:
            lower, upper = self.app.drone.collision_bounds
            radius = math.hypot(
                max(abs(lower.x), abs(upper.x)),
                max(abs(lower.y), abs(upper.y))
            ) * self.app.drone.SCALE
            bottom = lower.z * self.app.drone.SCALE
            top = upper.z * self.app.drone.SCALE
        lo, hi = obstacle.getTightBounds(self.app.render)
        return (
            (lo.x - radius - margin, lo.y - radius - margin, lo.z - top - margin),
            (hi.x + radius + margin, hi.y + radius + margin, hi.z - bottom + margin)
        )

    def clear_starting_position(self):
        """Move the drone clear if a randomly spawned box overlaps it."""
        position = self.app.drone.node.getPos(self.app.render)
        boxes = [box for _, box in self.expanded_boxes()]
        # Every correction increases X, so it cannot re-enter a cleared box.
        for lo, hi in sorted(boxes, key=lambda box: box[1][0]):
            if all(lo[i] < position[i] < hi[i] for i in range(3)):
                position.x = hi[0] + 0.001
        self.app.drone.node.setPos(self.app.render, position)

    def constrain_movement(self, previous_position):
        position = self.app.drone.node.getPos(self.app.render)
        blocked_obstacle = None
        smallest_fraction = 1.0
        for obstacle, box in self.expanded_boxes():
            fraction = safe_fraction(previous_position, position, [box])
            if fraction < smallest_fraction:
                smallest_fraction = fraction
                blocked_obstacle = obstacle
        if blocked_obstacle is not None:
            # Keep the whole step rejected, then let LIDAR replan around the
            # obstacle that stopped the drone instead of repeatedly retrying it.
            self.app.drone.node.setPos(self.app.render, previous_position)
            return blocked_obstacle
        return None
