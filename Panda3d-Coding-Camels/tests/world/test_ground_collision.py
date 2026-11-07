import unittest

from world.ground_collision import GroundHeightIndex


class GroundHeightIndexTests(unittest.TestCase):
    def test_flat_ground_and_outside_map(self):
        ground = GroundHeightIndex([((0, 0, 3), (10, 0, 3), (0, 10, 3))])
        self.assertEqual(ground.max_height(1, 1, 2, 2), 3)
        self.assertIsNone(ground.max_height(8, 8, 9, 9))
        self.assertIsNone(ground.max_height(100, 100, 101, 101))

    def test_slope_is_clipped_to_drone_footprint(self):
        ground = GroundHeightIndex([((0, 0, 0), (10, 0, 10), (0, 10, 0))])
        self.assertAlmostEqual(ground.max_height(1, 1, 2, 2), 2)

    def test_peak_inside_footprint(self):
        ground = GroundHeightIndex([((0, 0, 0), (1, 1, 9), (2, 0, 0))])
        self.assertEqual(ground.max_height(-1, -1, 3, 3), 9)

    def test_highest_overlapping_surface_and_reversed_winding(self):
        ground = GroundHeightIndex([
            ((0, 0, 2), (10, 0, 2), (0, 10, 2)),
            ((0, 10, 5), (10, 0, 5), (0, 0, 5)),
        ])
        self.assertEqual(ground.max_height(1, 1, 2, 2), 5)

    def test_negative_coordinates_and_grid_boundaries(self):
        ground = GroundHeightIndex([
            ((-16, -16, -4), (16, -16, -4), (-16, 16, -4)),
        ])
        self.assertEqual(ground.max_height(-9, -9, -8, -8), -4)
        self.assertEqual(ground.max_height(-1, -1, 0, 0), -4)

    def test_vertical_triangles_are_ignored(self):
        ground = GroundHeightIndex([
            ((0, 0, 0), (10, 0, 0), (0, 10, 0)),
            ((1, 1, 0), (1, 1, 20), (1, 2, 20)),
        ])
        self.assertEqual(ground.max_height(1, 1, 2, 2), 0)

    def test_index_excludes_distant_triangles(self):
        triangles = [((x, 0, 0), (x + 1, 0, 0), (x, 1, 0))
                     for x in range(0, 10000, 16)]
        ground = GroundHeightIndex(triangles)
        self.assertEqual(len(ground.cells[(0, 0)]), 1)
        self.assertEqual(ground.max_height(0, 0, 0.5, 0.5), 0)


if __name__ == "__main__":
    unittest.main()
