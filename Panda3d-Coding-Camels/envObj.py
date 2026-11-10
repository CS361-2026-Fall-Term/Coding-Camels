# from panda3d.core import Vec3, CollisionSphere, CollisionBox, CollisionNode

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