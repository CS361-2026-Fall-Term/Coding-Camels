"""Person-detection cone visualization.

A display-only indicator showing the operator where the drone's downward
person-detection cone is pointing and how far it reaches. The cone's pose
(origin, direction, range) is computed by the sensing layer; this class
only renders it.

The visual is aimed along its local +Y axis. The proxy that does the actual
collision test lives in sensing/lidar.py as person_broadphase_np.
"""
from panda3d.core import (
    Point3, Vec3, LineSegs,
    Geom, GeomNode, GeomTriangles, GeomVertexData,
    GeomVertexFormat, GeomVertexWriter, TransparencyAttrib,
)


class PersonConeVisual:
    """Renders the translucent detection cone in proxy-local coordinates."""

    def __init__(self, render, base_range, ray_count=3):
        self.render = render
        self.base_range = base_range
        self.ray_count = ray_count

        self.root = render.attachNewNode("person_detection_cone_visual_root")
        self._fill = None
        self._outline = None
        self._build_cone()

    def _build_cone(self):
        """Draw the fill + outline once. Pose is set later via set_pose()."""
        direction = Vec3(0, 1, 0)
        right = Vec3(1, 0, 0)
        cone_up = Vec3(0, 0, 1)
        directions = self._get_cone_directions(direction, right, cone_up)
        endpoints = [d * self.base_range for d in directions]

        vertex_data = GeomVertexData(
            "person_detection_cone",
            GeomVertexFormat.getV3c4(),
            Geom.UHStatic,
        )
        vertex_writer = GeomVertexWriter(vertex_data, "vertex")
        color_writer = GeomVertexWriter(vertex_data, "color")
        vertex_writer.addData3f(0, 0, 0)
        color_writer.addData4f(1.0, 0.45, 0.05, 0.40)
        for point in endpoints:
            vertex_writer.addData3f(point)
            color_writer.addData4f(1.0, 0.45, 0.05, 0.40)

        triangles = GeomTriangles(Geom.UHStatic)
        for column in range(2):
            triangles.addVertices(0, column + 1, column + 2)
            triangles.addVertices(0, 7 + column, 8 + column)
        for row in range(2):
            triangles.addVertices(0, row * 3 + 3, (row + 1) * 3 + 3)
            triangles.addVertices(0, row * 3 + 1, (row + 1) * 3 + 1)
        for row in range(2):
            for column in range(2):
                top_left = row * 3 + column + 1
                top_right = top_left + 1
                bottom_left = top_left + 3
                bottom_right = bottom_left + 1
                triangles.addVertices(top_left, top_right, bottom_right)
                triangles.addVertices(top_left, bottom_right, bottom_left)
        triangles.closePrimitive()

        cone_geom = Geom(vertex_data)
        cone_geom.addPrimitive(triangles)
        cone_node = GeomNode("person_detection_cone")
        cone_node.addGeom(cone_geom)

        self._fill = self.root.attachNewNode(cone_node)
        self._fill.setTransparency(TransparencyAttrib.MAlpha)
        self._fill.setTwoSided(True)
        self._fill.setLightOff()
        self._fill.setDepthTest(True)
        self._fill.setDepthWrite(False)
        self._fill.setBin("transparent", 0)

        lines = LineSegs()
        lines.setColor(1.0, 0.75, 0.15, 1.0)
        lines.setThickness(2.5)
        for endpoint in endpoints:
            lines.moveTo(0, 0, 0)
            lines.drawTo(endpoint)
        for row in range(self.ray_count):
            first = row * self.ray_count
            lines.moveTo(endpoints[first])
            for column in range(1, self.ray_count):
                lines.drawTo(endpoints[first + column])
        for column in range(self.ray_count):
            lines.moveTo(endpoints[column])
            for row in range(1, self.ray_count):
                lines.drawTo(endpoints[row * self.ray_count + column])

        self._outline = self.root.attachNewNode(lines.create())
        self._outline.setLightOff()
        self._outline.setDepthTest(True)
        self._outline.setDepthWrite(False)
        self._outline.setBin("transparent", 1)

    def _get_cone_directions(self, direction, right, cone_up):
        """Nine rays spread 20 degrees around the sensor centerline."""
        directions = []
        angle_offsets = (-20.0, 0.0, 20.0)
        for horizontal_angle in angle_offsets:
            horizontal_spread = 1.0
            if horizontal_angle != 0:
                import math
                horizontal_spread = math.tan(math.radians(horizontal_angle))
            else:
                horizontal_spread = 0.0
            for vertical_angle in angle_offsets:
                if vertical_angle != 0:
                    import math
                    vertical_spread = math.tan(math.radians(vertical_angle))
                else:
                    vertical_spread = 0.0
                ray_direction = Vec3(
                    direction
                    + right * horizontal_spread
                    + cone_up * vertical_spread
                )
                ray_direction.normalize()
                directions.append(ray_direction)
        return directions

    def set_pose(self, origin, direction, sensor_range):
        """Position, aim, and scale the cone to match the sensor's current pose."""
        scale = sensor_range / self.base_range
        self.root.setPos(self.render, origin)
        self.root.lookAt(self.render, origin + direction)
        self.root.setScale(scale)
