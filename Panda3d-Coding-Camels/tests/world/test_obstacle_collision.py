import unittest

from world.obstacle_collision import safe_fraction


class ObstacleCollisionTests(unittest.TestCase):
    boxes = [((0, 0, 0), (2, 2, 2))]

    def test_stops_before_box_even_when_endpoint_is_beyond_it(self):
        fraction = safe_fraction((-10, 1, 1), (10, 1, 1), self.boxes)
        self.assertLess(fraction, 0.5)
        self.assertAlmostEqual(fraction, 0.5, places=5)

    def test_vertical_approach_from_above_and_below(self):
        self.assertLess(safe_fraction((1, 1, 10), (1, 1, -10), self.boxes), 0.4)
        self.assertLess(safe_fraction((1, 1, -10), (1, 1, 10), self.boxes), 0.5)

    def test_can_pass_above_or_beside_box(self):
        self.assertEqual(safe_fraction((-10, 1, 3), (10, 1, 3), self.boxes), 1)
        self.assertEqual(safe_fraction((-10, 3, 1), (10, 3, 1), self.boxes), 1)

    def test_can_move_away_from_or_along_contact(self):
        self.assertEqual(safe_fraction((0, 1, 1), (-10, 1, 1), self.boxes), 1)
        self.assertEqual(safe_fraction((0, 1, 1), (0, 2, 1), self.boxes), 1)
        self.assertEqual(safe_fraction((0, 1, 1), (1, 1, 1), self.boxes), 0)

    def test_nearest_obstacle_wins(self):
        boxes = [((5, 0, 0), (6, 2, 2)), *self.boxes]
        self.assertLess(safe_fraction((-10, 1, 1), (10, 1, 1), boxes), 0.5)


if __name__ == "__main__":
    unittest.main()
