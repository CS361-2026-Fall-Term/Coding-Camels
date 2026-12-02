from panda3d.core import CollisionNode, CollisionTube, CollisionSphere, Point3, BitMask32
from world.collision_masks import (
    add_lidar_collision_box,
    add_lidar_collision_shapes,
)
import random
import math

DRONE_MASK = BitMask32.bit(1)
MIN_OBJECT_SCALE = 0.8
MAX_OBJECT_SCALE = 1.5
DRONE_SPAWN_CLEARANCE = 5.0

# --------------------------------------------------
# PARENT ENVIRONMENT OBJECT
# --------------------------------------------------

class EnvironmentObject:

    def __init__(self, collision_node, model, render):
        self.collision_node = collision_node
        self.model = model
        self.render = render

    def add_collision(self, x, y, z):
        raise NotImplementedError

    def add_visual(self, x, y, z):
        # Transforms per object while sharing the model geometry.
        instance = self.render.attachNewNode(self.__class__.__name__.lower())
        self.model.instanceTo(instance)
        instance.setPos(x, y, z)
        instance.setH(random.uniform(0, 360))
        instance.setScale(random.uniform(MIN_OBJECT_SCALE, MAX_OBJECT_SCALE))
        instance.setTag("object_type", self.__class__.__name__.lower())
        self.add_lidar_collision(instance)
        return instance

    def add_lidar_collision(self, instance):
        add_lidar_collision_box(instance)


# --------------------------------------------------
# TREE
# --------------------------------------------------

class Tree(EnvironmentObject):

    def __init__(self, collision_node, model, render):
        self.height = 8.0
        self.radius = 0.3

        super().__init__(collision_node, model, render)

    def add_lidar_collision(self, instance):
        bounds = self.model.getTightBounds(self.model)
        if bounds is None:
            raise RuntimeError("Cannot determine bounds for the tree model.")

        minimum, maximum = bounds
        model_height = maximum.y - minimum.y
        canopy_bottom = minimum.y + model_height * 0.32
        canopy_center = Point3(
            (minimum.x + maximum.x) / 2,
            (canopy_bottom + maximum.y) / 2,
            (minimum.z + maximum.z) / 2,
        )
        canopy_radius = max(
            (maximum.x - minimum.x) / 2,
            (maximum.y - canopy_bottom) / 2,
            (maximum.z - minimum.z) / 2,
            0.001,
        )
        trunk = CollisionTube(
            Point3(0, minimum.y, 0),
            Point3(0, max(canopy_bottom, minimum.y + 0.001), 0),
            self.radius,
        )
        branches = CollisionSphere(canopy_center, canopy_radius)
        add_lidar_collision_shapes(instance, (trunk, branches))

    def add_collision(self, x, y, z):
        trunk = CollisionTube(Point3(x, y, z), Point3(x, y, z + self.height), self.radius)
        self.collision_node.addSolid(trunk)

    def add_visual(self, x, y, z):
        instance = super().add_visual(x, y, z)
        instance.setHpr(0, 90, 0)
        return instance



# --------------------------------------------------
# SHRUB
# --------------------------------------------------

class Shrub(EnvironmentObject):

    def __init__(self, collision_node, model, render):
        self.radius = 1.5

        super().__init__(collision_node, model, render)


    def add_collision(self, x, y, z):
        shrub = CollisionSphere(x, y, z + self.radius, self.radius)
        self.collision_node.addSolid(shrub)

    def add_visual(self, x, y, z):
        instance = super().add_visual(x, y, z)
        return instance


# --------------------------------------------------
# ROCK
# --------------------------------------------------

class Rock(EnvironmentObject):

    def __init__(self, collision_node, model, render):
        self.radius = random.uniform(0.5, 2.0)  #visual should match collision radius???

        super().__init__(collision_node, model, render)


    def add_collision(self, x, y, z):
        rock = CollisionSphere(x, y, z + self.radius, self.radius)
        self.collision_node.addSolid(rock)
    
    def add_visual(self, x, y, z):
        instance = super().add_visual(x, y, z)
        return instance


# --------------------------------------------------
# ENVIRONMENT GENERATOR
# --------------------------------------------------

class EnvironmentGenerator:

    def __init__(
        self,
        render,
        loader,
        get_ground_height,
        terrain_bounds,
        chunk_size=100,
        protected_positions=(),
    ):
        self.render = render

        self.loader = loader
        self.models = {
            Tree: self.loader.loadModel("assets/tree.obj"),
            Shrub: self.loader.loadModel("assets/bush.obj"),
            Rock: self.loader.loadModel("assets/rock.obj")
        }

        self.get_ground_height = get_ground_height

        self.chunk_size = chunk_size

        self.min_x = terrain_bounds[0].x
        self.max_x = terrain_bounds[1].x

        self.min_y = terrain_bounds[0].y
        self.max_y = terrain_bounds[1].y
        self.protected_positions = tuple(
            (position[0], position[1]) for position in protected_positions
        )
        self.spawn_obstacles = []
        self.spawn_exclusion_radius = self._get_spawn_exclusion_radius()

        self.chunks = {}

        self.create_chunks()

    def _get_spawn_exclusion_radius(self):
        """Bound the largest scaled object footprint plus drone clearance."""
        radius = 0.0
        for object_type, model in self.models.items():
            bounds = model.getTightBounds()
            if bounds is None:
                raise RuntimeError(
                    f"Cannot determine bounds for {object_type.__name__} model"
                )
            minimum, maximum = bounds
            # Trees rotate 90 degrees in Tree.add_visual, moving source Z to Y.
            horizontal_y = (
                max(abs(minimum.z), abs(maximum.z))
                if object_type is Tree
                else max(abs(minimum.y), abs(maximum.y))
            )
            horizontal_x = max(abs(minimum.x), abs(maximum.x))
            radius = max(radius, math.hypot(horizontal_x, horizontal_y))

        # 5 m covers the drone's configured spawn footprint with a margin.
        return radius * MAX_OBJECT_SCALE + DRONE_SPAWN_CLEARANCE

    def _is_spawn_protected(self, x, y):
        radius_squared = self.spawn_exclusion_radius ** 2
        return any(
            (x - protected_x) ** 2 + (y - protected_y) ** 2 < radius_squared
            for protected_x, protected_y in self.protected_positions
        )


    # --------------------------------------------------
    # CREATE COLLISION CHUNKS
    # --------------------------------------------------

    def create_chunks(self):
        number_x = math.ceil((self.max_x - self.min_x) / self.chunk_size)
        number_y = math.ceil((self.max_y - self.min_y) / self.chunk_size)

        for x in range(number_x):
            for y in range(number_y):
                collision_node = CollisionNode(f"environment_{x}_{y}")
                collision_node.setIntoCollideMask(DRONE_MASK)
                collision_node.setFromCollideMask(BitMask32.allOff())

                node_path = self.render.attachNewNode(collision_node)
                node_path.setPos(
                    self.min_x + x * self.chunk_size,
                    self.min_y + y * self.chunk_size,
                    0
                )

                self.chunks[(x, y)] = node_path


    # --------------------------------------------------
    # FIND APPROPRIATE CHUNK
    # --------------------------------------------------

    def get_chunk(self, x, y):
        chunk_x = int((x - self.min_x) // self.chunk_size)
        chunk_y = int((y - self.min_y) // self.chunk_size)
        return self.chunks.get((chunk_x, chunk_y))


    # --------------------------------------------------
    # GENERATE ENVIRONMENT
    # --------------------------------------------------

    def generate(self, number_of_objects):
        object_types = [(Tree, 0.15), (Shrub, 0.55), (Rock, 0.30)]

        min_distance = 5.0
        positions = []
        spatial_grid = {}

        attempts = 0
        max_attempts = number_of_objects * 20

        while (len(positions) < number_of_objects and attempts < max_attempts):
            attempts += 1

            x = random.uniform(self.min_x, self.max_x)
            y = random.uniform(self.min_y, self.max_y)
            if self._is_spawn_protected(x, y):
                continue

            cell = (int((x - self.min_x) // min_distance), int((y - self.min_y) // min_distance))

            valid = True
            # Check neighboring spatial cells.
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    neighbor = (cell[0] + dx, cell[1] + dy)

                    for px, py in spatial_grid.get(neighbor, []):
                        if ((x - px) ** 2 + (y - py) ** 2) < min_distance ** 2:
                            valid = False
                            break

                    if not valid:
                        break

                if not valid:
                    break

            if not valid:
                continue

            # Find terrain elevation.
            z = self.get_ground_height(x, y)
            if z is None or z[1] != "Terrain":
                continue
            z = z[0]

            # Find collision chunk.
            chunk = self.get_chunk(x, y)
            if chunk is None:
                continue

            # Select environmental object.
            object_class = random.choices(
                [item[0] for item in object_types],
                weights=[item[1] for item in object_types]
            )[0]

            obj = object_class(chunk.node(), self.models[object_class], self.render)

            # Convert world coordinates into chunk-local coordinates.
            local_x = x - chunk.getX(self.render)
            local_y = y - chunk.getY(self.render)

            obj.add_collision(local_x, local_y, z)
            obj.add_visual(x, y, z)

            self.spawn_obstacles.append((x, y, obj.radius))

            positions.append((x, y, z))

            spatial_grid.setdefault(cell, []).append((x, y))

        print(
            f"Generated {len(positions)} environmental objects "
            f"after {attempts} placement attempts."
        )

        return positions