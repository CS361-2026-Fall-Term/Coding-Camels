from panda3d.core import WindowProperties, OrthographicLens

class Minimap:
    def __init__(self, base):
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
        self.camera.setPos(0, 0, 2000)
        self.camera.lookAt(base.render, 0, 0, 0)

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