import unittest

from world.map_selection import (
    ANCHOR_LAT, ANCHOR_LON, ASSET, EARTH_RADIUS_M, TILE_SIZE_M,
    build_tile_obj, coordinate_limits, parse_lkp, select_tile,
)


def coordinate_at(east_m, north_m):
    from math import cos, degrees, radians
    lat = ANCHOR_LAT + degrees(north_m / EARTH_RADIUS_M)
    lon = ANCHOR_LON + degrees(east_m / (EARTH_RADIUS_M * cos(radians(ANCHOR_LAT))))
    return lat, lon


class MapSelectionTests(unittest.TestCase):
    def test_anchor_is_in_southeast_corner_tile(self):
        selected = select_tile(ANCHOR_LAT, ANCHOR_LON)
        self.assertEqual((selected.column, selected.row), (9, 0))

    def test_internal_boundary_selects_north_east_tile(self):
        lat, lon = coordinate_at(-9_000, 1_000)
        selected = select_tile(lat, lon)
        self.assertEqual((selected.column, selected.row), (1, 1))

    def test_outer_edges_are_inclusive(self):
        south, west, north, east = coordinate_limits()
        nw = select_tile(north, west)
        self.assertEqual((nw.column, nw.row), (0, 9))
        self.assertEqual(select_tile(south, east).column, 9)

    def test_outside_and_bad_input_are_rejected(self):
        with self.assertRaises(ValueError):
            select_tile(ANCHOR_LAT, ANCHOR_LON - 0.5)
        with self.assertRaises(ValueError):
            parse_lkp("not coordinates")

    def test_tile_bounds_are_one_kilometer(self):
        lat, lon = coordinate_at(-4_500, 2_500)
        selected = select_tile(lat, lon)
        self.assertAlmostEqual(selected.bounds[2] - selected.bounds[0], TILE_SIZE_M)
        self.assertAlmostEqual(selected.bounds[3] - selected.bounds[1], TILE_SIZE_M)

    def test_obj_crop_keeps_materials_and_reduces_faces(self):
        selected = select_tile(ANCHOR_LAT, ANCHOR_LON)
        cropped = build_tile_obj(selected)
        with open(cropped, encoding="utf-8") as stream:
            crop_text = stream.read()
        with ASSET.open(encoding="utf-8", errors="replace") as stream:
            source_face_count = sum(line.startswith("f ") for line in stream)
        crop_face_count = sum(line.startswith("f ") for line in crop_text.splitlines())
        self.assertIn("mtllib 10kmTerrainLand.mtl", crop_text)
        self.assertIn("usemtl Terrain", crop_text)
        self.assertGreater(crop_face_count, 0)
        self.assertLess(crop_face_count, source_face_count)


if __name__ == "__main__":
    unittest.main()
