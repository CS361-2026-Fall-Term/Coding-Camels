"""Waypoint marker spheres: yellow for the current target, green for the rest."""
from panda3d.core import NodePath


class WaypointMarkers:
    """Renders one sphere per queued waypoint. Display-only, no collision."""

    def __init__(self, render, loader):
        self.render = render
        self._model: NodePath = loader.loadModel("assets/sphere.obj")
        self._model.setScale(1.5)
        self._model.setLightOff()
        self._model.setTwoSided(True)
        self.markers: list[NodePath] = []

    def refresh(self, waypoints):
        """Rebuild all markers from the current waypoint list.

        Called when the queue changes (enqueue, pop, initial load). Not called
        every frame — the markers don't move between queue changes.
        """
        for marker in self.markers:
            marker.removeNode()
        self.markers.clear()
        for i, wp in enumerate(waypoints):
            marker = self._model.copyTo(self.render)
            marker.setPos(wp)
            if i == 0:
                marker.setColor(1.0, 1.0, 0.0, 1.0)   # yellow = current target
            else:
                marker.setColor(0.0, 1.0, 0.0, 1.0)   # green = pending
            marker.setTag("object_type", "waypoint_marker")
            self.markers.append(marker)
