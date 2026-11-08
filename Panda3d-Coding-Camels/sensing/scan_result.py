"""Structured return from a camera scan.

Two payloads:
    detections  — for mission / HUD (what was found)
    rays        — for debug visuals (how it was tested)

Both are tuples for immutability. Neither carries NodePaths beyond what
`Detection` already exposes; `RayRecord` is pure value data so the debug
package can render it without holding references into the scene.
"""
from dataclasses import dataclass
from panda3d.core import Point3

from sensing.lidar import Detection


@dataclass(frozen=True)
class RayRecord:
    """One ray fired by the camera sensor. Pure value data for debug visuals."""
    origin: Point3          # world-space ray start (camera position at scan time)
    end: Point3             # world-space ray end (hit point, or candidate corner if no hit)
    hit: bool               # True if the ray reached the tagged candidate (visible)
    candidate_type: str = ""  # object_type of the candidate this ray was aimed at


@dataclass(frozen=True)
class ScanResult:
    """Everything one camera scan produced.

    `detections` is empty when nothing was visible this tick — the sensor
    simply has no news. `rays` is empty when the broadphase rejected every
    candidate before any ray was fired.
    """
    detections: tuple[Detection, ...] = ()
    rays: tuple[RayRecord, ...] = ()
