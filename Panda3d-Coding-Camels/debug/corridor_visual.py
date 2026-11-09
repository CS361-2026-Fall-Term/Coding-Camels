"""Green/red wireframe box showing the LIDAR's forward sensing corridor."""
import math
from panda3d.core import LineSegs, Point3


class CorridorVisual:
    """Wireframe box showing the volume the LIDAR is currently scanning.

    Two pre-built LineSegs (green + red) toggle based on scan result,
    avoiding the Panda3D quirk where NodePath.setColor doesn't override
    vertex colors on a GeomNode built from LineSegs.

    Parented to `render`, not the drone — position and orientation are set
    per frame from the last scan's direction. This matches the original
    behavior where autonomous mode pointed the corridor at the target,
    not just along the drone's heading.
    """

    def __init__(self, render, range_units, width, height):
        self.range = range_units
        self.width = width
        self.height = height
        self._visible = False
        self._obstacle_detected = False

        hw = width / 2
        hh = height / 2
        self._start_corners = [
            Point3(-hw, 0, -hh),
            Point3( hw, 0, -hh),
            Point3( hw, 0,  hh),
            Point3(-hw, 0,  hh),
        ]
        self._end_corners = [
            Point3(-hw, range_units, -hh),
            Point3( hw, range_units, -hh),
            Point3( hw, range_units,  hh),
            Point3(-hw, range_units,  hh),
        ]

        self._root = render.attachNewNode("corridor_visual_root")
        self._green_np = self._root.attachNewNode(
            self._make_ls((0.2, 1.0, 0.2, 1.0))
        )
        self._red_np = self._root.attachNewNode(
            self._make_ls((1.0, 0.2, 0.2, 1.0))
        )
        for np in (self._green_np, self._red_np):
            np.setLightOff()
            np.setDepthTest(False)
            np.setBin("fixed", 105)

        self._apply()

    def _make_ls(self, color):
        ls = LineSegs()
        ls.setColor(*color)
        ls.setThickness(3)
        for i in range(4):
            n = (i + 1) % 4
            ls.moveTo(self._start_corners[i]); ls.drawTo(self._start_corners[n])
            ls.moveTo(self._end_corners[i]);   ls.drawTo(self._end_corners[n])
            ls.moveTo(self._start_corners[i]); ls.drawTo(self._end_corners[i])
        return ls.create()

    def set_pose(self, world_pos, world_direction):
        """Place the corridor at world_pos, aimed along world_direction."""
        self._root.setPos(world_pos)
        horizontal = math.hypot(world_direction.x, world_direction.y)
        h = math.degrees(math.atan2(-world_direction.x, world_direction.y))
        if horizontal > 0.001:
            p = math.degrees(math.atan2(world_direction.z, horizontal))
        else:
            p = 90.0 if world_direction.z > 0 else -90.0
        self._root.setHpr(h, p, 0)

    def set_obstacle_detected(self, detected):
        self._obstacle_detected = detected
        self._apply()

    def set_visible(self, visible):
        self._visible = visible
        self._apply()

    def _apply(self):
        show_green = self._visible and not self._obstacle_detected
        show_red = self._visible and self._obstacle_detected
        self._green_np.show() if show_green else self._green_np.hide()
        self._red_np.show() if show_red else self._red_np.hide()
