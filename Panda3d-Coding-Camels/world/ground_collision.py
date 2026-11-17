"""Static terrain queries using a grid, without gameplay collision traversals."""
from math import floor


class GroundHeightIndex:
    def __init__(self, triangles, cell_size=8.0):
        if cell_size <= 0:
            raise ValueError("cell_size must be positive")
        self.cell_size = cell_size
        self.triangles = []
        self.cells = {}
        for triangle in triangles:
            a, b, c = triangle
            area = ((b[0] - a[0]) * (c[1] - a[1])
                    - (b[1] - a[1]) * (c[0] - a[0]))
            if abs(area) < 1e-10:
                continue
            points = tuple(tuple(p) for p in triangle)
            bounds = (min(p[0] for p in points), min(p[1] for p in points),
                      max(p[0] for p in points), max(p[1] for p in points))
            index = len(self.triangles)
            self.triangles.append((bounds, points))
            for cell in self._cells_for(*bounds):
                self.cells.setdefault(cell, []).append(index)
        if not self.triangles:
            raise ValueError("Terrain has no usable ground triangles")

    def _cells_for(self, min_x, min_y, max_x, max_y):
        for x in range(floor(min_x / self.cell_size), floor(max_x / self.cell_size) + 1):
            for y in range(floor(min_y / self.cell_size), floor(max_y / self.cell_size) + 1):
                yield x, y

    @classmethod
    def from_model(cls, terrain, render):
        from panda3d.core import GeomVertexReader

        def triangles():
            paths = list(terrain.findAllMatches("**/+GeomNode"))
            if terrain.node().isGeomNode() and terrain not in paths:
                paths.append(terrain)
            for path in paths:
                transform = path.getMat(render)
                for geom_index in range(path.node().getNumGeoms()):
                    geom = path.node().getGeom(geom_index)
                    reader = GeomVertexReader(geom.getVertexData(), "vertex")
                    vertices = []
                    while not reader.isAtEnd():
                        vertices.append(tuple(transform.xformPoint(reader.getData3())))
                    for primitive_index in range(geom.getNumPrimitives()):
                        primitive = geom.getPrimitive(primitive_index).decompose()
                        for index in range(primitive.getNumPrimitives()):
                            start = primitive.getPrimitiveStart(index)
                            end = primitive.getPrimitiveEnd(index)
                            if end - start == 3:
                                yield tuple(vertices[primitive.getVertex(i)]
                                            for i in range(start, end))

        return cls(triangles())

    def max_height(self, min_x, min_y, max_x, max_y):
        """Highest terrain under a rectangle, or None outside the terrain.

        Clip nearby triangles to the footprint, interpolating height at edges.
        This also finds peaks between the footprint's center and corners.
        """
        candidates = set()
        for cell in self._cells_for(min_x, min_y, max_x, max_y):
            candidates.update(self.cells.get(cell, ()))
        highest = None
        for index in candidates:
            bounds, points = self.triangles[index]
            if (bounds[2] < min_x or bounds[0] > max_x
                    or bounds[3] < min_y or bounds[1] > max_y):
                continue
            for axis, edge, sign in ((0, min_x, 1), (0, max_x, -1),
                                     (1, min_y, 1), (1, max_y, -1)):
                if not points:
                    break
                clipped = []
                previous = points[-1]
                previous_distance = sign * (previous[axis] - edge)
                for current in points:
                    distance = sign * (current[axis] - edge)
                    if (distance >= 0) != (previous_distance >= 0):
                        t = previous_distance / (previous_distance - distance)
                        clipped.append(tuple(previous[i] + t * (current[i] - previous[i])
                                             for i in range(3)))
                    if distance >= 0:
                        clipped.append(current)
                    previous, previous_distance = current, distance
                points = clipped
            if points:
                height = max(p[2] for p in points)
                highest = height if highest is None else max(highest, height)
        return highest

    def height_at(self, x, y):
        """
        Return terrain height at a specific XY coordinate.

        Uses the spatial grid to find nearby triangles,
        then interpolates the height within the triangle.

        Returns None if the coordinate is outside the terrain.
        """

        # Find the spatial grid cell containing the point.
        cell = (floor(x / self.cell_size), floor(y / self.cell_size))
        candidates = self.cells.get(cell, ())

        for index in candidates:
            bounds, points = self.triangles[index]
            a, b, c = points

            # Check triangle boundaries.
            if (
                x < bounds[0] - 1e-7 or
                x > bounds[2] + 1e-7 or
                y < bounds[1] - 1e-7 or
                y > bounds[3] + 1e-7
            ):
                continue

            # Calculate barycentric coordinates.
            denominator = ( (b[1] - c[1]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[1] - c[1]))

            if abs(denominator) < 1e-10:
                continue

            u = ((b[1] - c[1]) * (x - c[0]) + (c[0] - b[0]) * (y - c[1])) / denominator

            v = ((c[1] - a[1]) * (x - c[0]) + (a[0] - c[0]) * (y - c[1])) / denominator

            w = 1.0 - u - v

            # Check whether the point is inside the triangle.
            tolerance = 1e-7

            if (u >= -tolerance and v >= -tolerance and w >= -tolerance):
                # Interpolate terrain elevation.
                z = (u * a[2] + v * b[2] + w * c[2])
                return z

        return None
