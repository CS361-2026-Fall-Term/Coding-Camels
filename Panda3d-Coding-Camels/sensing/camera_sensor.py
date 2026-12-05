"""Camera-based person detection: frustum broadphase + corner raycast.

The rig is world-parented so the sensor's aim is gimbal-stabilized: the
drone body can yaw freely and the sensor stays pointed where the operator
left it, up to ±GIMBAL_YAW_LIMIT from the drone's heading. Past the limit,
the sensor is dragged along with the drone body (real gimbal behavior).

Aim and zoom are exposed via adjust_aim() / adjust_fov(). Input binding
happens in ui/camera_controller.py; this class is state-only.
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


CORNER_SHRINK = 0.02


def _shortest_angle_diff(a, b):
    """Shortest signed angular difference a - b, in (-180, 180]."""
    return (a - b + 180.0) % 360.0 - 180.0


class CameraSensor:
    def __init__(
        self,
        app,
        fov=75.0,
        pitch=-90.0,
        near=0.1,
        far=40.0,
        scan_interval=0.10,
        object_types=("person",),
        fov_min=25.0,
        fov_max=90.0,
        yaw_limit=120.0,
        pitch_limit=85.0,
        return_speed=180.0,
    ):
        self.app = app
        self.scan_interval = scan_interval
        self.scan_elapsed = scan_interval
        self.object_types = object_types

        self._return_speed = return_speed
        self._yaw_limit = yaw_limit
        self._pitch_limit = pitch_limit
        self._fov_min = fov_min
        self._fov_max = fov_max
        self._pitch_override = None

        # Aim state — world-absolute orientation of the sensor.
        self._aim_yaw = app.drone.node.getH(app.render)
        self._aim_pitch = pitch
        self._default_pitch = pitch
        self._is_aiming = False
        self._auto_aim_enabled = True

        self.detection_rig = app.render.attachNewNode("camera_sensor_rig")
        self.detection_rig.setPos(app.render, app.drone.position)

        self.detection_lens = PerspectiveLens()
        self._near_clip = near
        self._base_far_clip = far
        self.detection_lens.setNearFar(self._near_clip, self._base_far_clip)

        w = app.win.getXSize()
        h = app.win.getYSize()
        self._aspect = w / h if h > 0 else 1.0
        init_h = math.degrees(
            2 * math.atan(self._aspect * math.tan(math.radians(fov) / 2))
        )
        self.detection_lens.set_fov(init_h, fov)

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
    # WEATHER API
    # ------------------------------------------------------------------

    def set_raining(self, is_raining):
        """Reduce camera detection range by half during rain."""
        if is_raining:
            far = self._base_far_clip * 0.5
        else:
            far = self._base_far_clip

        self.detection_lens.setNearFar(self._near_clip, far)

    # ------------------------------------------------------------------
    # AIM + ZOOM API
    # ------------------------------------------------------------------

    @property
    def fov(self):
        return self.detection_lens.getFov().getY()

    @property
    def aim_yaw(self):
        return self._aim_yaw

    @property
    def aim_pitch(self):
        return self._aim_pitch

    def set_aiming(self, aiming):
        """Called by the controller each frame based on arrow-key state."""
        self._is_aiming = aiming

    def set_pitch_override(self, pitch):
        """Force the rig pitch. Pass None to clear and resume normal auto-aim."""
        self._pitch_override = pitch

    @property
    def auto_aim_enabled(self):
        return self._auto_aim_enabled

    def set_auto_aim(self, enabled):
        """Enable/disable automatic drift-back to default when not actively aiming."""
        self._auto_aim_enabled = enabled

    def adjust_aim(self, dyaw_deg, dpitch_deg):
        """Move aim by deltas. Called only while operator presses arrow keys."""
        self._aim_yaw += dyaw_deg
        self._aim_pitch = max(-90.0, min(30.0, self._aim_pitch + dpitch_deg))

    def adjust_fov(self, delta_deg):
        import math
        current_v = self.detection_lens.getFov().getY()
        new_v = max(self._fov_min, min(self._fov_max, current_v + delta_deg))
        if new_v != current_v:
            new_h = math.degrees(
                2 * math.atan(self._aspect * math.tan(math.radians(new_v) / 2))
            )
            self.detection_lens.set_fov(new_h, new_v)

    def aim_at(self, world_point):
        """Set the initial aim target. Subject to return-to-default immediately after."""
        drone_pos = self.app.drone.position
        to_target = world_point - drone_pos
        horizontal = math.hypot(to_target.x, to_target.y)
        self._aim_yaw = math.degrees(math.atan2(-to_target.x, to_target.y))
        if horizontal > 0.001:
            self._aim_pitch = math.degrees(math.atan2(to_target.z, horizontal))

    # ------------------------------------------------------------------
    # SCAN
    # ------------------------------------------------------------------

    @property
    def last_result(self):
        return self._last_result

    def scan(self, world, dt):
        self._update_rig_pose(dt)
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

    def _update_rig_pose(self, dt):
        drone = self.app.drone
        self.detection_rig.setPos(self.app.render, drone.position)
        drone_h = drone.node.getH(self.app.render)

        # Return to default (drone heading, straight down) when not actively aiming.
        if not self._is_aiming and self._auto_aim_enabled:
            yaw_target = drone_h
            pitch_target = self._default_pitch  # This is now -90.0

            yaw_diff = _shortest_angle_diff(yaw_target, self._aim_yaw)
            pitch_diff = pitch_target - self._aim_pitch

            max_step = self._return_speed * dt
            if abs(yaw_diff) <= max_step:
                self._aim_yaw = yaw_target
            else:
                self._aim_yaw += math.copysign(max_step, yaw_diff)
            if abs(pitch_diff) <= max_step:
                self._aim_pitch = pitch_target
            else:
                self._aim_pitch += math.copysign(max_step, pitch_diff)

        # Gimbal yaw limit: ±120° offset from drone heading.
        yaw_offset = _shortest_angle_diff(self._aim_yaw, drone_h)
        yaw_offset = max(-self._yaw_limit, min(self._yaw_limit, yaw_offset))
        self._aim_yaw = drone_h + yaw_offset

        # Pitch bound (absolute): -90 (straight down) to +30 (slightly up).
        self._aim_pitch = max(-90.0, min(30.0, self._aim_pitch))

        if self._pitch_override is not None: 
            self._aim_pitch = self._pitch_override

        self.detection_rig.setHpr(self.app.render, self._aim_yaw, self._aim_pitch, 0)

    def _enumerate_candidates(self, world):
        candidates = []
        person = getattr(world, "person", None)
        if person is not None:
            if person.node.getNetTag("object_type") in self.object_types:
                candidates.append(person.node)
        return candidates

    def _test_candidate(self, node):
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
                visible_count += 1
                ray_records.append(RayRecord(
                    origin=Point3(origin), end=Point3(corner),
                    hit=True, candidate_type=target_type,
                ))
                continue

            entry = self._queue.getEntry(0)
            hit_pos = entry.getSurfacePoint(self.app.render)
            hit_type = entry.getIntoNodePath().getNetTag("object_type")
            is_hit = (hit_type == target_type)
            if is_hit:
                visible_count += 1
            ray_records.append(RayRecord(
                origin=Point3(origin), end=Point3(hit_pos),
                hit=is_hit, candidate_type=target_type,
            ))

        if visible_count == 0:
            return None, ray_records

        target_pos = node.getPos(self.app.render)
        return Detection(
            object=node, object_type=target_type,
            position=Point3(target_pos), bounds=bounds,
            distance=(target_pos - origin).length(),
        ), ray_records

    def _corner_points(self, bounds):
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
        cam_space = self.detection_rig.getRelativePoint(self.app.render, world_point)
        flags = frustum.contains(cam_space)
        return bool(flags & (BoundingVolume.IF_some | BoundingVolume.IF_all))
