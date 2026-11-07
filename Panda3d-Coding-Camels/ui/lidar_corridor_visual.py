"""LIDAR sensing corridor visualization.

This is a display-only indicator: it shows the operator where the drone is
scanning, not what it actually sees. It renders the LIDAR rays' bounding
corridor as a wireframe box that follows the drone's heading.

Not to be confused with anything the sensing layer produces — the sensing
layer returns `Detection` objects; this class just draws a helper box.
"""
from panda3d.core import Vec3, Point3, LineSegs


class LidarCorridorVisual:
    """Renders the LIDAR sensing corridor as a wireframe box."""

    def __init__(self, render, scan_range, width, height, scan_interval):
        self.render = render
        self.range = scan_range
        self.width = width
        self.height = height
        self.scan_interval = scan_interval

        self.visual = None
        self.visual_direction = Vec3(1, 0, 0)
        self.visual_elapsed = scan_interval

    def update(self, pos, direction, obstacle_detected):
        """Draw the corridor at pos facing direction. Color reflects detection."""
        self.clear()
        direction = Vec3(direction)
        if direction.length() == 0:
            return
        direction.normalize()

        # Calculate a horizontal perpendicular vector for the corridor.
        side = Vec3(-direction.y, direction.x, 0)

        if side.length() == 0:
            side = Vec3(1, 0, 0)
        else:
            side.normalize()
        end_pos = pos + direction * self.range

        # The color indicates whether an obstacle is currently detected.
        lines = LineSegs()
        if obstacle_detected:
            lines.setColor(1, 0, 0, 1)
        else:
            lines.setColor(0, 1, 0, 1)
        lines.setThickness(3)

        # Four corners at the beginning and end of the sensing corridor.
        start_corners = [
            pos + side * self.width + Vec3(0, 0, self.height / 2),
            pos - side * self.width + Vec3(0, 0, self.height / 2),
            pos - side * self.width - Vec3(0, 0, self.height / 2),
            pos + side * self.width - Vec3(0, 0, self.height / 2)
        ]

        end_corners = [
            end_pos + side * self.width + Vec3(0, 0, self.height / 2),
            end_pos - side * self.width + Vec3(0, 0, self.height / 2),
            end_pos - side * self.width - Vec3(0, 0, self.height / 2),
            end_pos + side * self.width - Vec3(0, 0, self.height / 2)
        ]

        for i in range(4):
            next_index = (i + 1) % 4
            lines.moveTo(start_corners[i])
            lines.drawTo(start_corners[next_index])
            lines.moveTo(end_corners[i])
            lines.drawTo(end_corners[next_index])
            lines.moveTo(start_corners[i])
            lines.drawTo(end_corners[i])
        self.visual = self.render.attachNewNode(lines.create())

    def update_heading_visual(self, dt, obstacle_detected=False, target=None):
        """Refresh the visible LIDAR corridor so it follows the drone's yaw."""
        self.visual_elapsed += dt
        if self.visual_elapsed < self.scan_interval:
            return
        self.visual_elapsed = 0.0
        direction = Vec3(drone_forward)
        if target is not None:
            direction = Vec3(target) - drone_pos
            if direction.length() == 0:
                direction = Vec3(drone_forward)
        self.visual_direction = Vec3(direction)
        self.update_visual(drone_pos, self.visual_direction, obstacle_detected)

    def update_from_drone(self, dt, drone_pos, drone_forward,
                          obstacle_detected=False, target=None):
        """Throttled refresh based on drone pose. Follows target direction if given."""
        self.visual_elapsed += dt
        if self.visual_elapsed < self.scan_interval:
            return
        self.visual_elapsed = 0.0
        direction = Vec3(drone_forward)
        if target is not None:
            direction = Vec3(target) - drone_pos
            if direction.length() == 0:
                direction = Vec3(drone_forward)
        self.visual_direction = Vec3(direction)
        self.update(drone_pos, self.visual_direction, obstacle_detected)

    def clear(self):
        """Remove the current visual node, if any."""
        if self.visual is not None:
            self.visual.removeNode()
            self.visual = None
