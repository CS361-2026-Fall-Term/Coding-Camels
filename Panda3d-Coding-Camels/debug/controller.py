"""Coordinator: one toggle, three visual subsystems."""
from debug.collision_visuals import CollisionBoxVisual
from debug.frustum_visual import FrustumVisual
from debug.ray_visuals import RayVisuals


class DebugController:
    """Single entry point for debug visualization. Everything is off by default."""

    def __init__(self, render):
        self.render = render
        self.enabled = False
        self._collision_visuals = []
        self._frustum_visual = None
        self._ray_visuals = RayVisuals(render)

    def register_object(self, node):
        """Add a red AABB outline for one scene object."""
        visual = CollisionBoxVisual(self.render, node)
        self._collision_visuals.append(visual)
        if self.enabled:
            visual.set_visible(True)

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

    def toggle(self):
        self.enabled = not self.enabled
        for visual in self._collision_visuals:
            visual.set_visible(self.enabled)
        if self._frustum_visual is not None:
            self._frustum_visual.set_visible(self.enabled)
        self._ray_visuals.set_visible(self.enabled)
        print(f"Debug: {'ON' if self.enabled else 'OFF'}")
