"""Missing-person model: loads, styles, places, and LIDAR-tags the mesh."""
from panda3d.core import Material
from world.collision_masks import add_lidar_collision_box


class MissingPerson:
    """The search target. Vibrant blue, tagged 'person', LIDAR-detectable.

    Placed at (x, y, terrain_z) at construction. Never moves after that.
    """

    def __init__(self, render, loader, terrain_get_z, x, y):
        self.node = loader.loadModel("assets/CodingCamelsHumanSitting.obj")
        self.node.setTwoSided(True)
        self.node.setTag("object_type", "person")

        human = self.node.find("**/human")
        if human.isEmpty():
            raise RuntimeError(
                "Could not find the human node in "
                "assets/CodingCamelsHumanSitting.obj"
            )
        material = Material()
        material.setShininess(0)
        material.setDiffuse((0.0, 0.0, 1.0, 1.0))
        material.setAmbient((0.0, 0.0, 0.5, 1.0))
        human.setMaterial(material, 1)

        self.node.reparentTo(render)
        self.z = terrain_get_z(x, y)
        self.node.setPos(x, y, self.z)
        self.node.setHpr(0, 90, 0)
        self.node.setScale(3.0)

        add_lidar_collision_box(self.node)

        print(f"THE PERSON MODEL IS AT LOCATION: {x}, {y}, {self.z} THIS WILL BE ALTERED BY PROBABILITY MAP")

    @property
    def position(self):
        return self.node.getPos()
