"""Camera-based person detection: frustum broadphase + corner raycast.

Replaces the person-detection cone that used to live in LidarController.
Obstacle sensing stays in LidarController; this class only handles targets
whose tag appears in `object_types` (default: "person").

Per scan:
    1. Enumerate tagged candidates (world.person.node today).
    2. Frustum test each of the candidate's 8 AABB corners.
    3. If at least one corner is in frustum, cast rays at each in-frustum
       corner. First hit is the candidate → visible. First hit is something
       else → blocked.

Cost per scan: O(candidates) frustum tests + O(visible corners) raycasts.
Candidates out of view cost one frustum test each, no raycast.
"""
import math

from panda3d.core import (
    BoundingVolume, BitMask32, CollisionHandlerQueue, CollisionNode,
    CollisionRay, CollisionTraverser, PerspectiveLens, Point3, Vec3,
)

from sensing.helpers import get_object_bounds
from sensing.lidar import Detection
from sensing.scan_result import RayRecord, ScanResult
from world.collision_masks import LIDAR_COLLISION_MASK


CORNER_SHRINK = 0.02    # aim rays slightly inside the AABB to avoid grazing misses


class CameraSensor:
    """Detects tagged candidates in a downward-tilted camera frustum."""

    def __init__(
        self,
        app,
        fov=75.0,
        pitch=-45.0,          # rig pitch in degrees; negative = looking down
        near=0.1,
        far=100.0,
        scan_interval=0.10,
        object_types=("person",),
    ):
        self.app = app
        self.pitch = pitch
        self.scan_interval = scan_interval
        self.scan_elapsed = scan_interval      # scan on first update
        self.object_types = object_types

        # Detection rig — lives in world space, position tracks the drone.
        # Kept under render (not drone) so future gimbal code can aim it
        # independently without re-parenting.
        self.detection_rig = app.render.attachNewNode("camera_sensor_rig")
        self.detection_rig.setPos(app.render, app.drone.position)
        self.detection_rig.setHpr(app.render, 0.0, pitch, 0.0)

        self.detection_lens = PerspectiveLens()
        self.detection_lens.setFov(fov)
        self.detection_lens.setNearFar(near, far)

        # Single ray, re-used for every candidate test.
        self._traverser = CollisionTraverser("camera_sensor_traverser")
        self._queue = CollisionHandlerQueue()
        self._ray_node = CollisionNode("camera_sensor_ray")
        self._ray_node.setFromCollideMask(LIDAR_COLLISION_MASK)
        self._ray_node.setIntoCollideMask(BitMask32.allOff())
        self._ray_solid = CollisionRay(Point3(0, 0, 0), Vec3(0, 1, 0))
        self._ray_node.addSolid(self._ray_solid)
        self._ray_np = app.render.attachNewNode(self._ray_node)
        self._traverser.addCollider(self._ray_np, self._queue)

        self._last_result = ScanResult()

    # ------------------------------------------------------------------
    # PUBLIC API
    # ------------------------------------------------------------------

    @property
    def last_result(self) -> ScanResult:
        return self._last_result

    def scan(self, world, dt) -> ScanResult:
        """Throttled scan. Returns the most recent ScanResult.

        The rig pose updates every frame regardless of scan throttle — this
        keeps the camera view smooth when it's parented to the rig.
        """
        self._update_rig_pose()          # ← moved above the throttle
        self.scan_elapsed += dt
        if self.scan_elapsed < self.scan_interval:
            return self._last_result
        self.scan_elapsed = 0.0

        detections = []
        ray_records = []
        for candidate in self._enumerate_candidates(world):
            detection, rays = self._test_candidate(candidate)
            if detection is not None:
                detections.append(detection)
            ray_records.extend(rays)

        self._last_result = ScanResult(
            detections=tuple(detections),
            rays=tuple(ray_records),
        )
        return self._last_result

    # ------------------------------------------------------------------
    # INTERNALS
    # ------------------------------------------------------------------

    def _update_rig_pose(self):
        """Track the drone's position; keep the fixed downward pitch."""
        drone = self.app.drone
        self.detection_rig.setPos(self.app.render, drone.position)
        drone_h = drone.node.getH(self.app.render)
        self.detection_rig.setHpr(self.app.render, drone_h, self.pitch, 0)

    def _enumerate_candidates(self, world):
        """Return NodePaths whose object_type is in self.object_types."""
        candidates = []
        person = getattr(world, "person", None)
        if person is not None:
            if person.node.getNetTag("object_type") in self.object_types:
                candidates.append(person.node)
        # Add future candidates (vehicles, decoys) here.
        return candidates

    def _test_candidate(self, node):
        """Return (Detection | None, list[RayRecord]) for one candidate."""
        origin = self.detection_rig.getPos(self.app.render)
        bounds = get_object_bounds(self.app.render, node)
        if bounds is None:
            return None, []

        corners = self._corner_points(bounds)
        in_frustum = [c for c in corners if self._point_in_frustum(c)]
        if not in_frustum:
            return None, []

        target_type = node.getNetTag("object_type")
        visible_count = 0
        ray_records = []

        for corner in in_frustum:
            to_corner = corner - origin
            dist = to_corner.length()
            if dist < 0.001:
                continue
            direction = to_corner / dist

            self._ray_solid.setOrigin(origin)
            self._ray_solid.setDirection(direction)
            self._queue.clearEntries()
            self._traverser.traverse(self.app.render)
            self._queue.sortEntries()

            if self._queue.getNumEntries() == 0:
                # No collision solid between camera and corner. Treat as
                # visible (conservative false-positive beats false-negative).
                visible_count += 1
                ray_records.append(RayRecord(
                    origin=Point3(origin),
                    end=Point3(corner),
                    hit=True,
                    candidate_type=target_type,
                ))
                continue

            entry = self._queue.getEntry(0)
            hit_pos = entry.getSurfacePoint(self.app.render)
            hit_node = entry.getIntoNodePath()
            hit_type = hit_node.getNetTag("object_type")

            is_hit = (hit_type == target_type)
            if is_hit:
                visible_count += 1

            ray_records.append(RayRecord(
                origin=Point3(origin),
                end=Point3(hit_pos),
                hit=is_hit,
                candidate_type=target_type,
            ))

        if visible_count == 0:
            return None, ray_records

        target_pos = node.getPos(self.app.render)
        return Detection(
            object=node,
            object_type=target_type,
            position=Point3(target_pos),
            bounds=bounds,
            distance=(target_pos - origin).length(),
        ), ray_records

    def _corner_points(self, bounds):
        """8 corners of the AABB, shrunk inward to avoid grazing misses."""
        min_pt, max_pt = bounds
        center = (min_pt + max_pt) / 2
        half = (max_pt - min_pt) / 2
        return [
            center + Point3(
                dx * (half.x - CORNER_SHRINK),
                dy * (half.y - CORNER_SHRINK),
                dz * (half.z - CORNER_SHRINK),
            )
            for dx in (-1, 1) for dy in (-1, 1) for dz in (-1, 1)
        ]

    def _point_in_frustum(self, world_point):
        frustum = self.detection_lens.makeBounds()
        cam_space = self.detection_rig.getRelativePoint(
            self.app.render, world_point
        )
        flags = frustum.contains(cam_space)
        return bool(flags & (BoundingVolume.IF_some | BoundingVolume.IF_all))
