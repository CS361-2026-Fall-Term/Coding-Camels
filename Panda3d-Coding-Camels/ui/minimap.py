from panda3d.core import WindowProperties, OrthographicLens

class Minimap:
    def __init__(self, base, terrain=None):
        self.base = base

        properties = WindowProperties()
        properties.setSize(800, 600)
        properties.setOrigin(100, 100)
        properties.setTitle("Minimap")

        self.window = base.openWindow(props = properties, makeCamera = True, keepCamera = False)

        if self.window is None:
            raise RuntimeError("Minimap Broken :(")

        self.camera = base.camList[-1]
        self.camera.reparentTo(base.render)
        self.lens = OrthographicLens()
        # Keep X/Y scale consistent for terrain and overlay even when the OBJ
        # contains steep elevation changes or a few missing edge samples.
        self.lens.setFilmSize(1500, 1125)
        self.lens.setNearFar(1, 10000)
        self.camera.node().setLens(self.lens)
        center_z = 0.0
        if terrain is not None:
            center_z = (terrain._bounds_min.z + terrain._bounds_max.z) / 2.0
        self.camera.setPos(0, 0, center_z + 2500)
        self.camera.lookAt(base.render, 0, 0, center_z)

    def set_position(self, x, y, z):
        self.camera.setPos(x, y, z)

    def look_at(self, x, y, z):
        self.camera.lookAt(x, y, z)

    def destroy(self):
        if self.window:
            self.base.closeWindow(self.window)
            self.window = None
            self.camera = None


# -----Future Changes------
    #---Orthographic lens---
    # # makes objects bigger or smaller based on value (instead of distance from camera)
    # # Place just after camera variable named
    # self.lens = OrthographicLens()
    # self.lens.setFilmSize(20, 15) # width and height of visible area
    # self.camera.node().setLens(self.lens)
