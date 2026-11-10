from panda3d.core import (
    WindowProperties, OrthographicLens, NodePath, Camera, PGTop,
    Point2, Point3, Vec3, Plane, MouseWatcher,
)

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
<<<<<<< Updated upstream
        self.camera.setPos(0, 0, 2000)
        self.camera.lookAt(base.render, 0, 0, 0)
=======
        self.lens = OrthographicLens()
        self.lens.setFilmSize(20, 15)
        # Keep X/Y scale consistent for terrain and overlay even when the OBJ
        # contains steep elevation changes or a few missing edge samples.
        self.lens.setFilmSize(1500, 1125)
        self.lens.setNearFar(1, 10000)
        self.camera.node().setLens(self.lens)
        self.camera.node().setLens(self.lens)
        center_z = 0.0
        if terrain is not None:
            center_z = (terrain._bounds_min.z + terrain._bounds_max.z) / 2.0
        self.camera.setPos(0, 0, center_z + 2500)
        self.camera.lookAt(base.render, 0, 0, center_z)
        self._setup_2d_overlay()

    def _setup_2d_overlay(self):
        props = self.window.getProperties()
        self.aspect = props.getXSize() / max(1, props.getYSize())

        # Own 2D scene graph (NOT base.render2d, or the main HUD would show up here).
        self.render2d = NodePath("minimap-render2d")
        self.render2d.setDepthTest(False)
        self.render2d.setDepthWrite(False)
        self.render2d.setMaterialOff(1)
        self.render2d.setTwoSided(True)

        # Scene is x in [-aspect, aspect], z in [-1, 1], so no aspect scaling node.
        self.aspect2d = self.render2d.attachNewNode(PGTop("minimap-aspect2d"))

        lens2d = OrthographicLens()
        lens2d.setFilmSize(2, 2)
        lens2d.setNearFar(-1000, 1000)
        cam_node = Camera("minimap-cam2d")
        cam_node.setLens(lens2d)
        self._cam2d = self.render2d.attachNewNode(cam_node)
        self.aspect2d.setScale(1.0 / self.aspect, 1, 1)

        # Draw on top of the 3D display region (which has sort 0).
        self._dr2d = self.window.makeMonoDisplayRegion()
        self._dr2d.setSort(10)
        self._dr2d.setClearDepthActive(True)
        self._dr2d.setIncompleteRender(False)
        self._dr2d.setCamera(self._cam2d)

        np = self.base.setupMouse(self.window, True)
        # Depending on version this returns the watcher or its ButtonThrower child.
        if isinstance(np.node(), MouseWatcher):
            watcher_np = np
        else:
            watcher_np = np.getParent()
        self.mouse_watcher = watcher_np.node()
        self.aspect2d.node().setMouseWatcher(self.mouse_watcher)

    def screen_to_world(self, mouse):
        """Normalized window coords (-1..1) -> world (x, y), or None."""
        near, far = Point3(), Point3()
        if not self.lens.extrude(mouse, near, far):
            return None
        render = self.base.render
        near_w = render.getRelativePoint(self.camera, near)
        far_w = render.getRelativePoint(self.camera, far)
        hit = Point3()
        if Plane(Vec3(0, 0, 1), Point3(0, 0, 0)).intersectsLine(hit, near_w, far_w):
            return hit.x, hit.y
        return None

    def world_to_screen(self, x, y):
        """World (x, y) -> normalized window coords (-1..1), or None."""
        p3 = self.camera.getRelativePoint(self.base.render, Point3(x, y, 0))
        p2 = Point2()
        return Point2(p2) if self.lens.project(p3, p2) else None
>>>>>>> Stashed changes

    def set_position(self, x, y, z):
        self.camera.setPos(x, y, z)

    def look_at(self, x, y, z):
        self.camera.lookAt(x, y, z)

    def destroy(self):
        if self.window:
            self.render2d.removeNode()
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