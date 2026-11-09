"""The world: terrain, person, and (once a drone exists) obstacles."""
from world.terrain import Terrain
from world.person import MissingPerson
from world.obstacles import ObstacleManager


class World:
    """Aggregates the static world plus obstacles once a drone exists.

    Construction order: terrain and person are ready on __init__. Obstacles
    need a drone reference (for spawn positioning and swept collision), so
    the caller invokes spawn_obstacles(drone) after the drone is built.
    """

    def __init__(self, render, loader):
        self.render = render
        self.loader = loader
        self.terrain = Terrain(render, loader)
        self.obstacles = None

    def initialize_person(self, person_xy):
        """Reposition the person in the world. Call before spawn_obstacles."""
        self.person = MissingPerson(
            self.render, self.loader, self.terrain.get_z ,
            person_xy[0], person_xy[1],
        )
    def spawn_obstacles(self, app, drone):
        """Create randomly-positioned obstacles. Call after drone exists."""
        self.obstacles = ObstacleManager(app)
        self.obstacles.clear_starting_position()

    def constrain_movement(self, previous_position):
        """Delegate to obstacles if spawned. Returns blocking obstacle or None."""
        if self.obstacles is None:
            return None
        return self.obstacles.constrain_movement(previous_position)
