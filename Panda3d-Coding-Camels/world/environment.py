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

        # Create an instance of the shared model.
        instance = self.model.instanceTo(self.render)

        instance.setPos(x, y, z)

        # Randomize orientation.
        instance.setH(random.uniform(0, 360))

        # Randomize size slightly.
        scale = random.uniform(0.8, 1.2)
        instance.setScale(scale)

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

        # #tree test
        # test_tree = self.models[Tree].copyTo(self.render)
        # test_tree.setPos(0, 30, 20)
        # test_tree.setScale(1)
        # test_tree.setHpr(0, 90, 0)
        # test_tree.setColor(1, 0, 0, 1)
        # print("TEST TREE CREATED")
        # print("POSITION:", test_tree.getPos(self.render))
        # print("BOUNDS:", test_tree.getTightBounds())

        #test code
        for object_type, model in self.models.items():
            if model.isEmpty():
                raise RuntimeError(
                    f"FAILED TO LOAD: {object_type.__name__}"
                )
            print(f"Successfully loaded: {object_type.__name__}")
            bounds = model.getTightBounds()
            print(f"Model bounds: {bounds}")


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

        tempCtr = 0 #!!!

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

            tempCtr+=1  #!!!
            if tempCtr % 100 == 0:
                print(f"Generated {tempCtr} Items!\n{z}")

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


#---------My attempt----------
# class EnvObj:
#     # General parameters
#     SCALE = 1.0
#     ALTITUDE_SPEED = 50.0
#     MOVE_SPEED = 35.0
#     YAW_SPEED = 90.0

#     # Circle parameters
#     RADIUS = 30.0
#     ANGULAR_SPEED = 30.0   # deg/sec

#     def __init__(self, parent, STARTING_POSITION, childClass=False):
#         if childClass == False:
#             self.node = base.loader.load_model("assets/cube.obj")
#         self.node.reparent_to(parent)
#         self.node.set_scale(self.SCALE)
#         self.node.set_color(1.0, 0.0, 0.0, 1.0)

#         self.center = Vec3(STARTING_POSITION[0], STARTING_POSITION[1], 0.0)
#         self.altitude = STARTING_POSITION[2]
#         self.node.set_pos(Vec3(self.center.x + self.RADIUS,
#                                self.center.y,
#                                self.altitude))

# class Tree(EnvObj):
#     def __init__(self, parent, STARTING_POSITION):
#         self.node = base.loader.load_model("assets/cube.obj") #make blender file for this?
#         super().__init__(parent, STARTING_POSITION, True)
#         self.collisionNode = CollisionNode("tree")  #need unique ids for nav purposes?
#         self.collisionShape = CollisionBox(self.center, 0, 0, 0)  #can collisionPolygons get the shape from obj files?
#     pass

# class Shrub(EnvObj):
#     def __init__(self, parent, STARTING_POSITION):
#         self.node = base.loader.load_model("assets/sphere.obj")
#         super().__init__(parent, STARTING_POSITION, True)
#         self.collisionNode = CollisionNode("shrub")
#         self.collisionShape = CollisionSphere(self.center, 0, 0, 0)
#     pass

# class Rock(EnvObj):
#     def __init__(self, parent, STARTING_POSITION):
#         self.node = base.loader.load_model("assets/sphere.obj")
#         super().__init__(parent, STARTING_POSITION, True)
#         self.collisionNode = CollisionNode("rock")
#         self.stopCollisionShape = CollisionSphere(self.center, 0, 0, 0)
#     pass