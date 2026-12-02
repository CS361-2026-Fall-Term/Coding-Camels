"""Orange wireframe cone matching a PerspectiveLens frustum."""
import math
from panda3d.core import LineSegs, Point3


class FrustumVisual:
    """Draws the frustum of a PerspectiveLens, parented to a detection rig.

    The visual `range_cap` is the distance to the far rectangle. It can
    be shorter than the lens's actual far plane — the frustum shape is
    correct, only the far rectangle is drawn closer than the lens would
    project it. Tune for viewport fit.
    """

    def __init__(self, rig_np, lens, range_cap=30.0):
        self.rig = rig_np
        self.lens = lens
        self.range_cap = range_cap
        self.np = None
        self._build()

    def _build(self):
        fov_y = math.radians(self.lens.getFov().getY())
        aspect = self.lens.getAspectRatio() or 1.0
        near = max(self.lens.getNear(), 0.1)
        far = min(self.lens.getFar(), self.range_cap)
        
        # CameraSensor uses horizontal and vertical FOV from set_fov(h, v)
        # Let's get both vertical and horizontal FOV tangents correctly
        fov_h, fov_v = self.lens.getFov()
        tan_half_v = math.tan(math.radians(fov_v) / 2.0)
        tan_half_h = math.tan(math.radians(fov_h) / 2.0)

        hw_n = near * tan_half_h
        hh_n = near * tan_half_v
        hw_f = far * tan_half_h
        hh_f = far * tan_half_v

        near_rect = [
            Point3(-hw_n, near, -hh_n),
            Point3( hw_n, near, -hh_n),
            Point3( hw_n, near,  hh_n),
            Point3(-hw_n, near,  hh_n),
        ]
        far_rect = [
            Point3(-hw_f, far, -hh_f),
            Point3( hw_f, far, -hh_f),
            Point3( hw_f, far,  hh_f),
            Point3(-hw_f, far,  hh_f),
        ]
        apex = Point3(0, 0, 0)

        ls = LineSegs()
        ls.setColor(1.0, 0.55, 0.1, 1.0)
        ls.setThickness(2)

        for p in near_rect:
            ls.moveTo(apex)
            ls.drawTo(p)
        for i in range(4):
            ls.moveTo(near_rect[i])
            ls.drawTo(near_rect[(i + 1) % 4])
        for i in range(4):
            ls.moveTo(far_rect[i])
            ls.drawTo(far_rect[(i + 1) % 4])
        for i in range(4):
            ls.moveTo(near_rect[i])
            ls.drawTo(far_rect[i])

        self.np = self.rig.attachNewNode(ls.create())
        self.np.setLightOff()
        self.np.setDepthTest(False)
        self.np.setBin("fixed", 101)
        self.np.hide()

    def rebuild(self):
        """Tear down and re-create geometry from the current lens."""
        was_visible = self.np is not None and not self.np.isHidden()
        if self.np is not None:
            self.np.removeNode()
            self.np = None
        self._build()
        if was_visible:
            self.np.show()

    def set_visible(self, visible):
        if self.np is None:
            return
        if visible:
            self.np.show()
        else:
            self.np.hide()
