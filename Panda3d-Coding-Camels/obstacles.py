import random
from lidar import add_lidar_collision_box


class ObstacleManager:
    def __init__(self, app, obstacle_count=15):
        self.app = app
        self.obstacle_count = obstacle_count
        self.spawn_radius = 50.0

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
