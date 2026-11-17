"""Corvallis LKP-to-tile mapping for the available terrain OBJ.

The source has a 1,250 Blender-unit horizontal footprint. It is exported at
1/8 scale, so the matching Panda3D terrain scale restores its 10 km extent.
The supplied southeast coordinate anchors a local Corvallis meter frame.
"""
from dataclasses import dataclass
from math import cos, floor, radians
from pathlib import Path
import shutil
import tempfile

ANCHOR_LAT = 44.6000
ANCHOR_LON = -123.3000
TERRAIN_SCALE = 8.0
SOURCE_HALF_EXTENT = 625.0
MAP_SIZE_M = SOURCE_HALF_EXTENT * 2 * TERRAIN_SCALE
TILE_SIZE_M = 1000.0
TILE_COUNT = int(MAP_SIZE_M // TILE_SIZE_M)
TILE_CROP_MARGIN_M = 50.0
EARTH_RADIUS_M = 6_371_008.8
ASSET_DIR = Path(__file__).resolve().parents[1] / "assets" / "SplitObjsVersions"
ASSET_BY_LAYER = {
    "land": ASSET_DIR / "10kmTerrainLand.obj",
    "road": ASSET_DIR / "10kmTerrainRoads.obj",
    "building": ASSET_DIR / "10kmTerrainBuildings.obj",
}
ASSET = ASSET_BY_LAYER["land"]
SPLIT_OBJECT_HORIZONTAL_FACTOR = {"land": 1.0, "road": 10.0, "building": 10.0}


@dataclass(frozen=True)
class TileSelection:
    latitude: float
    longitude: float
    east_m: float
    north_m: float
    column: int
    row: int
    bounds: tuple[float, float, float, float]

    @property
    def local_xy(self):
        """LKP position relative to the selected tile's center, in meters."""
        x0, y0, x1, y1 = self.bounds
        return self.east_m + MAP_SIZE_M - (x0 + x1) / 2.0, self.north_m - (y0 + y1) / 2.0


def coordinate_limits():
    """Return approximate (south, west, north, east) limits for the footprint."""
    lat_delta = (MAP_SIZE_M / EARTH_RADIUS_M) * 180.0 / 3.141592653589793
    lon_delta = lat_delta / cos(radians(ANCHOR_LAT))
    return (ANCHOR_LAT, ANCHOR_LON - lon_delta,
            ANCHOR_LAT + lat_delta, ANCHOR_LON)


def select_tile(latitude, longitude):
    """Map decimal degrees to a 1 km tile; the SE and north/east outer edges
    are inclusive and assigned to the last tile on that axis.
    """
    lat, lon = float(latitude), float(longitude)
    if not (-90 <= lat <= 90 and -180 <= lon <= 180):
        raise ValueError("Latitude must be between -90 and 90 and longitude between -180 and 180.")
    north = radians(lat - ANCHOR_LAT) * EARTH_RADIUS_M
    east = radians(lon - ANCHOR_LON) * EARTH_RADIUS_M * cos(radians(ANCHOR_LAT))
    # Local +X is east and +Y is north; anchor is provisional southeast corner.
    x = east + MAP_SIZE_M
    y = north
    eps = 1e-7
    if x < -eps or y < -eps or x > MAP_SIZE_M + eps or y > MAP_SIZE_M + eps:
        raise ValueError("Position is outside the available terrain coverage.")
    x, y = min(MAP_SIZE_M, max(0.0, x)), min(MAP_SIZE_M, max(0.0, y))
    for edge in range(1, TILE_COUNT + 1):
        tile_edge = edge * TILE_SIZE_M
        if abs(x - tile_edge) < 1e-5:
            x = tile_edge
        if abs(y - tile_edge) < 1e-5:
            y = tile_edge
    col = min(TILE_COUNT - 1, int(floor(x / TILE_SIZE_M)))
    row = min(TILE_COUNT - 1, int(floor(y / TILE_SIZE_M)))
    return TileSelection(lat, lon, east, north, col, row,
                         (col * TILE_SIZE_M, row * TILE_SIZE_M,
                          min((col + 1) * TILE_SIZE_M, MAP_SIZE_M),
                          min((row + 1) * TILE_SIZE_M, MAP_SIZE_M)))


def parse_lkp(text):
    parts = [part.strip() for part in text.split(",")]
    if len(parts) != 2:
        raise ValueError("Enter latitude, longitude separated by a comma.")
    try:
        return select_tile(float(parts[0]), float(parts[1]))
    except ValueError as exc:
        if "could not convert" in str(exc):
            raise ValueError("Latitude and longitude must be decimal numbers.") from exc
        raise


def build_tile_obj(selection, layer="land"):
    """Write a material-preserving, padded OBJ crop for one split layer.

    Crossing triangles and a 50 m neighboring-data margin are retained so
    irregular mesh edges do not leave gaps at the selected tile boundary.
    """
    cache = Path(tempfile.gettempdir()) / "coding_camels_tile_cache"
    cache.mkdir(parents=True, exist_ok=True)
    if layer not in ASSET_BY_LAYER:
        raise ValueError(f"Unknown terrain layer: {layer}")
    source_asset = ASSET_BY_LAYER[layer]
    output = cache / f"{layer}_s{TERRAIN_SCALE}_m{TILE_CROP_MARGIN_M}_{selection.row}_{selection.column}.obj"
    mtl_source = source_asset.with_suffix(".mtl")
    mtl_output = cache / mtl_source.name
    if not output.exists() or output.stat().st_mtime < source_asset.stat().st_mtime:
        shutil.copy2(mtl_source, mtl_output)
        x0, y0, x1, y1 = selection.bounds
        x0 = max(0.0, x0 - TILE_CROP_MARGIN_M)
        y0 = max(0.0, y0 - TILE_CROP_MARGIN_M)
        x1 = min(MAP_SIZE_M, x1 + TILE_CROP_MARGIN_M)
        y1 = min(MAP_SIZE_M, y1 + TILE_CROP_MARGIN_M)
        object_factor = SPLIT_OBJECT_HORIZONTAL_FACTOR[layer]
        min_x = (-SOURCE_HALF_EXTENT + x0 / TERRAIN_SCALE) * object_factor
        max_x = (-SOURCE_HALF_EXTENT + x1 / TERRAIN_SCALE) * object_factor
        min_z = (SOURCE_HALF_EXTENT - y1 / TERRAIN_SCALE) * object_factor
        max_z = (SOURCE_HALF_EXTENT - y0 / TERRAIN_SCALE) * object_factor
        vertices = []
        with source_asset.open("r", encoding="utf-8", errors="replace") as src, \
                output.open("w", encoding="utf-8", newline="\n") as dst:
            for line in src:
                fields = line.split()
                if fields and fields[0] == "v":
                    vertices.append(tuple(map(float, fields[1:4])))
                    dst.write(line)
                elif fields and fields[0] == "f":
                    indices = []
                    for item in fields[1:]:
                        index = int(item.split("/", 1)[0])
                        indices.append(index - 1 if index > 0 else len(vertices) + index)
                    face_vertices = [vertices[i] for i in indices]
                    if (max(v[0] for v in face_vertices) >= min_x
                            and min(v[0] for v in face_vertices) <= max_x
                            and max(v[2] for v in face_vertices) >= min_z
                            and min(v[2] for v in face_vertices) <= max_z):
                        dst.write(line)
                elif fields and fields[0] == "mtllib":
                    dst.write(f"mtllib {mtl_source.name}\n")
                else:
                    dst.write(line)
    return str(output)
