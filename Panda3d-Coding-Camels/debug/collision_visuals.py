"""Red wireframe outlines around static scene objects."""
from panda3d.core import LineSegs, Point3


class CollisionBoxVisual:
    """A wireframe AABB for one scene object, positioned in world space."""

    def __init__(self, render, target_node):
        self.np = None
        bounds = target_node.getTightBounds(render)
        if bounds is None:
            return
        min_pt, max_pt = bounds

        corners = [
            Point3(x, y, z)
            for z in (min_pt.z, max_pt.z)
            for y in (min_pt.y, max_pt.y)
            for x in (min_pt.x, max_pt.x)
        ]
        # Order: (x,y,z) with x fastest, then y, then z.
        edges = [
            (0, 1), (2, 3), (4, 5), (6, 7),   # along x
            (0, 2), (1, 3), (4, 6), (5, 7),   # along y
            (0, 4), (1, 5), (2, 6), (3, 7),   # along z
        ]

        ls = LineSegs()
        ls.setColor(1.0, 0.2, 0.2, 1.0)
        ls.setThickness(1.5)
        for a, b in edges:
            ls.moveTo(corners[a])
            ls.drawTo(corners[b])

        self.np = render.attachNewNode(ls.create())
        self.np.setLightOff()
        self.np.setDepthTest(False)
        self.np.setBin("fixed", 100)
        self.np.hide()

    def set_visible(self, visible):
        if self.np is None:
            return
        if visible:
            self.np.show()
        else:
            self.np.hide()
