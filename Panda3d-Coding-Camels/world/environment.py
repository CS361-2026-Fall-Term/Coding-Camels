from panda3d.core import CollisionNode, CollisionTube, CollisionSphere, Point3, BitMask32
import random
import math

DRONE_MASK = BitMask32.bit(1)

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
        instance.setScale(random.uniform(0.8, 1.2))
        return instance


# --------------------------------------------------
# TREE
# --------------------------------------------------

class Tree(EnvironmentObject):

    def __init__(self, collision_node, model, render):
        self.height = 8.0
        self.radius = 0.5

        super().__init__(collision_node, model, render)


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
        chunk_size=100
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

        self.chunks = {}

        self.create_chunks()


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
            if z is None: # or z[1] != "Terrain":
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


            positions.append((x, y, z))

            spatial_grid.setdefault(cell, []).append((x, y))

        print(
            f"Generated {len(positions)} environmental objects "
            f"after {attempts} placement attempts."
        )

        return positions
    