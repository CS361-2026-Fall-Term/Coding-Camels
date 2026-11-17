from panda3d.core import (
    WindowProperties, OrthographicLens, NodePath, Camera, PGTop,
    Point2, Point3, Vec3, Plane, MouseWatcher,
    Geom, GeomNode, GeomTriangles, GeomVertexData, GeomVertexFormat,
    GeomVertexWriter,
)

class Minimap:
    def __init__(self, base, terrain=None, title="Minimap", origin=(100, 100)):
        self.base = base

        properties = WindowProperties()
        properties.setSize(800, 600)
        properties.setOrigin(origin[0], origin[1])
        properties.setTitle(title)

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

        self._setup_2d_overlay()

        center_z = 0.0
        if terrain is not None:
            center_z = (terrain._bounds_min.z + terrain._bounds_max.z) / 2.0
        self.camera.setPos(0, 0, center_z + 2500)
        self.camera.lookAt(base.render, 0, 0, center_z)


    def create_drone_marker(self, main_camera_mask):
        """Create a heading indicator shown on the minimap but not the main view."""
        vertex_data = GeomVertexData(
            "minimap-drone-marker", GeomVertexFormat.getV3(), Geom.UHStatic,
        )
        vertex = GeomVertexWriter(vertex_data, "vertex")
        for point in ((0, 8, 0), (-5, -5, 0), (5, -5, 0)):
            vertex.addData3f(*point)

        triangles = GeomTriangles(Geom.UHStatic)
        triangles.addVertices(0, 1, 2)
        triangles.closePrimitive()

        geometry = Geom(vertex_data)
        geometry.addPrimitive(triangles)
        marker_node = GeomNode("minimap-drone-marker")
        marker_node.addGeom(geometry)

        self._drone_marker = self.base.render.attachNewNode(marker_node)
        self._drone_marker.setScale(3)
        self._drone_marker.setColor(1.0, 0.2, 0.1, 1.0)
        self._drone_marker.setLightOff()
        self._drone_marker.setDepthTest(False)
        self._drone_marker.setDepthWrite(False)
        self._drone_marker.setBin("fixed", 50)
        self._drone_marker.hide(main_camera_mask)

    def update_drone_marker(self, drone):
        self._drone_marker.setPos(drone.node.getPos(self.base.render))
        self._drone_marker.setH(drone.node.getH(self.base.render))


    def _setup_2d_overlay(self):
        props = self.window.getProperties()
        self.aspect = props.getXSize() / max(1, props.getYSize())

        # Own 2D scene graph (NOT base.render2d, or the main HUD would show up here).
        self.render2d = NodePath("minimap-render2d")
        self.render2d.setDepthTest(False)
        self.render2d.setDepthWrite(False)
        self.render2d.setMaterialOff(1)
        self.render2d.setTwoSided(True)

        # Children use x in [-aspect, aspect], z in [-1, 1]. The 1/aspect scale
        # keeps click regions (normalized -1..1) aligned with what is drawn.
        self.aspect2d = self.render2d.attachNewNode(PGTop("minimap-aspect2d"))
        self.aspect2d.setScale(1.0 / self.aspect, 1, 1)

        lens2d = OrthographicLens()
        lens2d.setFilmSize(2, 2)
        lens2d.setNearFar(-1000, 1000)
        cam_node = Camera("minimap-cam2d")
        cam_node.setLens(lens2d)
        self._cam2d = self.render2d.attachNewNode(cam_node)

        self._dr2d = self.window.makeMonoDisplayRegion()
        self._dr2d.setSort(10)
        self._dr2d.setClearDepthActive(True)
        self._dr2d.setIncompleteRender(False)
        self._dr2d.setCamera(self._cam2d)

        np = self.base.setupMouse(self.window, True)
        # Depending on version this returns the watcher or its ButtonThrower child.
        watcher_np = np if isinstance(np.node(), MouseWatcher) else np.getParent()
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
