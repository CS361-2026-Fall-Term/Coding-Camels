"""Visual rain effect for the simulation."""
import random

from panda3d.core import LineSegs, NodePath


class RainEffect:
    """Displays falling rain around the camera."""

    def __init__(
        self,
        render,
        camera,
        task_mgr,
        drop_count=150,
        radius=35.0,
        height=25.0,
        fall_speed=35.0,
    ):
        self.render = render
        self.camera = camera
        self.task_mgr = task_mgr
        self.radius = radius
        self.height = height
        self.fall_speed = fall_speed
        self.is_active = False
        self.drops = []

        self.root = self.render.attachNewNode("rain_effect")
        self.root.hide()

        for i in range(drop_count):
            lines = LineSegs(f"rain_drop_{i}")
            lines.setThickness(1.2)
            lines.setColor(0.65, 0.75, 1.0, 0.55)
            lines.moveTo(0, 0, 0)
            lines.drawTo(0, 0, -1.2)

            drop = self.root.attachNewNode(lines.create())
            drop.setPos(
                random.uniform(-radius, radius),
                random.uniform(-radius, radius),
                random.uniform(0, height),
            )
            self.drops.append(drop)

        self.task_mgr.add(self._update, "rain_effect_update")

    def set_active(self, active):
        """Show or hide the rain."""
        self.is_active = active

        if active:
            self.root.show()
        else:
            self.root.hide()

    def _update(self, task):
        """Move rain drops downward and recycle them."""
        if not self.is_active:
            return task.cont

        dt = min(task.dt, 0.1)
        camera_pos = self.camera.getPos(self.render)

        for drop in self.drops:
            drop.setZ(drop.getZ() - self.fall_speed * dt)

            if drop.getZ() < camera_pos.getZ() - 2.0:
                drop.setPos(
                    random.uniform(-self.radius, self.radius),
                    random.uniform(-self.radius, self.radius),
                    random.uniform(
                        self.height * 0.5,
                        self.height,
                    ),
                )

        self.root.setPos(
            camera_pos.x,
            camera_pos.y,
            camera_pos.z,
        )

        return task.cont
