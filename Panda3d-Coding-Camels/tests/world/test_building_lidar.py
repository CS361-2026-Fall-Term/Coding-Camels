import unittest

from panda3d.core import Point3

from world.terrain import _connected_component_bounds


class BuildingLidarBoundsTests(unittest.TestCase):
    def test_vertical_wall_faces_define_full_building_height(self):
        triangles = [
            (Point3(0, 0, 0), Point3(0, 2, 0), Point3(0, 2, 12)),
            (Point3(0, 0, 0), Point3(0, 2, 12), Point3(0, 0, 12)),
            (Point3(0, 0, 12), Point3(2, 0, 12), Point3(2, 2, 12)),
        ]

        bounds = _connected_component_bounds(triangles)

        self.assertEqual(len(bounds), 1)
        minimum, maximum = bounds[0]
        self.assertEqual(minimum, Point3(0, 0, 0))
        self.assertEqual(maximum, Point3(2, 2, 12))

    def test_disconnected_buildings_keep_separate_bounds(self):
        triangles = [
            (Point3(0, 0, 0), Point3(0, 1, 0), Point3(0, 1, 4)),
            (Point3(10, 0, 0), Point3(10, 1, 0), Point3(10, 1, 7)),
        ]

        bounds = _connected_component_bounds(triangles)

        self.assertEqual(len(bounds), 2)
        self.assertEqual(
            {(minimum.x, maximum.x, maximum.z) for minimum, maximum in bounds},
            {(0, 0, 4), (10, 10, 7)},
        )


if __name__ == "__main__":
    unittest.main()
