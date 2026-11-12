"""Visualizes the 10x10 probability grid cells as wireframe outlines on the terrain in the 3D scene."""
from panda3d.core import NodePath, LineSegs, Vec4
from app.config import TERRAIN_WIDTH

class GridVisualizer:
    def __init__(self, render, loader, terrain=None):
        self.render = render
        self.root_node = self.render.attach_new_node("GridVisualizerNode")
        self._draw_grid(terrain)

    def _draw_grid(self, terrain):
        width, length = 10, 10
        half_width = TERRAIN_WIDTH / 2.0
        min_bound, max_bound = -half_width, half_width
        min_y_bound, max_y_bound = min_bound, max_bound
        
        if terrain and hasattr(terrain, '_bounds_min') and hasattr(terrain, '_bounds_max'):
            min_bound = terrain._bounds_min.x
            max_bound = terrain._bounds_max.x
            min_y_bound = terrain._bounds_min.y
            max_y_bound = terrain._bounds_max.y

        cell_width = (max_bound - min_bound) / width
        cell_height_span = (max_y_bound - min_y_bound) / length

        lines = LineSegs()
        lines.setThickness(2.0)
        lines.setColor(Vec4(0.0, 0.8, 1.0, 0.6))  # Cyan semi-transparent lines

        # Draw grid cells
        for r in range(length):
            for c in range(width):
                cell_min_x = min_bound + c * cell_width
                cell_max_y = max_y_bound - r * cell_height_span
                cell_min_y = cell_max_y - cell_height_span
                cell_max_x = cell_min_x + cell_width

                # Query heights at corners for contour hugging (or default to 0.0)
                z_tl = (terrain.get_z(cell_min_x, cell_max_y) if terrain else 0.0) + 10.0
                z_tr = (terrain.get_z(cell_max_x, cell_max_y) if terrain else 0.0) + 10.0
                z_bl = (terrain.get_z(cell_min_x, cell_min_y) if terrain else 0.0) + 10.0
                z_br = (terrain.get_z(cell_max_x, cell_min_y) if terrain else 0.0) + 10.0

                # Lift slightly above terrain to prevent z-fighting
                offset = 0.5
                z_tl += offset
                z_tr += offset
                z_bl += offset
                z_br += offset

                # Top edge
                lines.moveTo(cell_min_x, cell_max_y, z_tl)
                lines.drawTo(cell_max_x, cell_max_y, z_tr)
                # Right edge
                lines.drawTo(cell_max_x, cell_min_y, z_br)
                # Bottom edge
                lines.drawTo(cell_min_x, cell_min_y, z_bl)
                # Left edge
                lines.drawTo(cell_min_x, cell_max_y, z_tl)

        node = lines.create()
        grid_np = self.root_node.attachNewNode(node)
        grid_np.setBin("fixed", 40)
        grid_np.setDepthWrite(False)
        print("[GridVisualizer] Drawn 10x10 probability grid wireframes in 3D scene.")

    def destroy(self):
        if self.root_node:
            self.root_node.removeNode()
