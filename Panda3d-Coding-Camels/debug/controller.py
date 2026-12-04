"""Coordinator: one toggle, three visual subsystems."""
from debug.collision_visuals import CollisionBoxVisual
from debug.frustum_visual import FrustumVisual
from debug.ray_visuals import RayVisuals
from debug.corridor_visual import CorridorVisual
from debug.person_marker import PersonMarker

class DebugController:
    """Single entry point for debug visualization. Everything is off by default."""

    def __init__(self, render):
        self.render = render
        self.enabled = False
        self._collision_visuals = []
        self._frustum_visual = None
        self._ray_visuals = RayVisuals(render)
        self._corridor_visual = None
        self._person_marker = None

    def register_object(self, node):
        """Add a red AABB outline for one scene object."""
        visual = CollisionBoxVisual(self.render, node)
        self._collision_visuals.append(visual)
        if self.enabled:
            visual.set_visible(True)

    def attach_person_marker(self, person_node, main_camera_mask):
        """Attach a debug marker for the missing person visible in minimaps."""
        self._person_marker = PersonMarker(self.render, person_node, main_camera_mask)

    def attach_frustum(self, rig_np, lens):
        self._frustum_visual = FrustumVisual(
            rig_np, lens, range_cap=lens.getFar()
        )

    def rebuild_frustum(self):
        """Rebuild the frustum wireframe from the lens's current FOV."""
        if self._frustum_visual is not None:
            self._frustum_visual.rebuild()

    def on_scan(self, scan_result):
        """Feed the latest camera scan — updates ray visuals."""
        self._ray_visuals.update(scan_result.rays)

    def register_corridor(self, render, lidar):
        self._corridor_visual = CorridorVisual(
            render=render,
            range_units=lidar.range,
            width=lidar.width * 2,     # lidar.width is half-extent
            height=lidar.height,
        )
        if self.enabled:
            self._corridor_visual.set_visible(True)

    def update_corridor(self, drone_pos, scan_direction, obstacle_detected):
        if self._corridor_visual is None:
            return
        self._corridor_visual.set_pose(drone_pos, scan_direction)
        self._corridor_visual.set_obstacle_detected(obstacle_detected)

    def toggle(self):
        self.enabled = not self.enabled
        for visual in self._collision_visuals:
            visual.set_visible(self.enabled)
        if self._frustum_visual is not None:
            self._frustum_visual.set_visible(self.enabled)
        if self._corridor_visual is not None:
            self._corridor_visual.set_visible(self.enabled)
        if self._person_marker is not None:
            self._person_marker.set_visible(self.enabled)
        self._ray_visuals.set_visible(self.enabled)
        print(f"Debug: {'ON' if self.enabled else 'OFF'}")
