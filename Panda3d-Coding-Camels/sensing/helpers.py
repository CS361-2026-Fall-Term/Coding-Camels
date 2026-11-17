"""Pure helper functions shared across sensing and flight layers."""
from panda3d.core import Point3

LIDAR_OBSTACLE_TYPES = frozenset(("building", "tree", "shrub", "rock"))


def get_object_bounds(render, node):
    """Return (min: Point3, max: Point3) world-space bounds, or None."""
    result = node.getTightBounds(render)
    if result is None:
        return None
    lo, hi = result
    return lo, hi


def extract_obstacle_info(detections):
    """Summarize detections as (position, size, distance) dicts.

    Kept as a free function so both LidarController and any future
    mission layer can use it without importing LidarController.
    """
    info = []
    for detection in detections:
        obstacle_min, obstacle_max = detection.bounds
        info.append({
            "object": detection.object,
            "name": detection.object.getName(),
            "object_type": detection.object_type,
            "position": Point3(
                (obstacle_min.x + obstacle_max.x) / 2,
                (obstacle_min.y + obstacle_max.y) / 2,
                (obstacle_min.z + obstacle_max.z) / 2,
            ),
            "distance": detection.distance,
            "height": obstacle_max.z - obstacle_min.z,
            "bottom_z": obstacle_min.z,
            "top_z": obstacle_max.z,
            "bounds": detection.bounds,
            "distance_is_estimated": detection.distance_is_estimated,
        })
    return info


def get_obstacle_detections(detections):
    """Return detected buildings and environmental objects that flight must avoid."""
    return [d for d in detections if d.object_type in LIDAR_OBSTACLE_TYPES]
