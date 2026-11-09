"""Ray lines + endpoint markers from the last camera scan."""
from panda3d.core import (
    Geom, GeomNode, GeomTriangles, GeomVertexData, GeomVertexFormat,
    GeomVertexWriter, LineSegs,
)


def _make_octahedron_geom(name, radius):
    """Small octahedron — sphere-like marker without needing a model file."""
    fmt = GeomVertexFormat.getV3()
    vdata = GeomVertexData(name, fmt, Geom.UHStatic)
    vw = GeomVertexWriter(vdata, "vertex")
    vw.addData3f( radius, 0, 0)
    vw.addData3f(-radius, 0, 0)
    vw.addData3f(0,  radius, 0)
    vw.addData3f(0, -radius, 0)
    vw.addData3f(0, 0,  radius)
    vw.addData3f(0, 0, -radius)

    tris = GeomTriangles(Geom.UHStatic)
    for a, b, c in [
        (0, 2, 4), (2, 1, 4), (1, 3, 4), (3, 0, 4),
        (2, 0, 5), (1, 2, 5), (3, 1, 5), (0, 3, 5),
    ]:
        tris.addVertices(a, b, c)
    tris.closePrimitive()

    geom = Geom(vdata)
    geom.addPrimitive(tris)
    node = GeomNode(name + "_geom")
    node.addGeom(geom)
    return node


class RayVisuals:
    """Persistent container for the current scan's rays.

    Each scan tears down the previous lines + markers and rebuilds them.
    At 10 Hz scan rate this is ~80 small GeomNode allocations/sec — fine
    for a debug overlay, and cleaner than trying to diff ray sets.
    """

    ENDPOINT_RADIUS = 0.12
    HIT_COLOR = (0.2, 1.0, 0.3, 1.0)      # green
    BLOCKED_COLOR = (1.0, 0.3, 0.3, 1.0)  # red

    def __init__(self, render):
        self.render = render
        self._line_np = None
        self._endpoint_nps = []
        self._visible = False

    def update(self, ray_records):
        self._clear()
        if not ray_records:
            return

        ls = LineSegs()
        ls.setThickness(3)
        for ray in ray_records:
            ls.setColor(*(self.HIT_COLOR if ray.hit else self.BLOCKED_COLOR))
            ls.moveTo(ray.origin)
            ls.drawTo(ray.end)

        self._line_np = self.render.attachNewNode(ls.create())
        self._line_np.setLightOff()
        self._line_np.setDepthTest(False)
        self._line_np.setBin("fixed", 102)

        for ray in ray_records:
            geom = _make_octahedron_geom("ray_endpoint", self.ENDPOINT_RADIUS)
            np = self.render.attachNewNode(geom)
            np.setPos(ray.end)
            np.setColor(*(self.HIT_COLOR if ray.hit else self.BLOCKED_COLOR))
            np.setLightOff()
            np.setDepthTest(False)
            np.setBin("fixed", 103)
            self._endpoint_nps.append(np)

        if not self._visible:
            self._line_np.hide()
            for np in self._endpoint_nps:
                np.hide()

    def set_visible(self, visible):
        self._visible = visible
        if self._line_np is not None:
            if visible:
                self._line_np.show()
            else:
                self._line_np.hide()
        for np in self._endpoint_nps:
            if visible:
                np.show()
            else:
                np.hide()

    def _clear(self):
        if self._line_np is not None:
            self._line_np.removeNode()
            self._line_np = None
        for np in self._endpoint_nps:
            np.removeNode()
        self._endpoint_nps = []
