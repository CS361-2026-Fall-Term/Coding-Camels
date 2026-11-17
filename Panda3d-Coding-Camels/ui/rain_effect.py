"""Lightweight screen-space rain made from two alternating streak patterns."""
import random

from panda3d.core import LineSegs, TransparencyAttrib


class RainEffect:
    """Show animated rain streaks over the 3D view while weather is rainy."""

    FRAME_INTERVAL = 0.08
    STREAKS_PER_FRAME = 150

    def __init__(self, base):
        self._root = base.render2d.attachNewNode("rain_effect")
        self._frames = [self._make_frame(seed) for seed in (17, 29)]
        self._enabled = False
        self._elapsed = 0.0
        self._active_frame = 0
        self._root.hide()

    def set_raining(self, is_raining):
        self._enabled = bool(is_raining)
        self._elapsed = 0.0
        self._active_frame = 0
        if self._enabled:
            self._root.show()
            self._frames[0].show()
            self._frames[1].hide()
        else:
            self._root.hide()

    def update(self, dt):
        if not self._enabled:
            return

        self._elapsed += dt
        if self._elapsed < self.FRAME_INTERVAL:
            return

        self._elapsed %= self.FRAME_INTERVAL
        self._frames[self._active_frame].hide()
        self._active_frame = 1 - self._active_frame
        self._frames[self._active_frame].show()

    def _make_frame(self, seed):
        rng = random.Random(seed)
        lines = LineSegs(f"rain_streaks_{seed}")
        lines.setThickness(1.25)
        lines.setColor(0.78, 0.90, 1.0, 0.38)

        # render2d spans -1..1 in both axes. Each pattern uses a different
        # seeded arrangement so alternating them makes the streaks appear to fall.
        for _ in range(self.STREAKS_PER_FRAME):
            x = rng.uniform(-1.0, 1.0)
            z = rng.uniform(-1.0, 1.0)
            length = rng.uniform(0.025, 0.09)
            drift = length * rng.uniform(0.12, 0.30)
            lines.moveTo(x, 0, z)
            lines.drawTo(x - drift, 0, z - length)

        node = self._root.attachNewNode(lines.create())
        node.setTransparency(TransparencyAttrib.MAlpha)
        node.setLightOff()
        node.setDepthTest(False)
        node.setDepthWrite(False)
        node.hide()
        return node
