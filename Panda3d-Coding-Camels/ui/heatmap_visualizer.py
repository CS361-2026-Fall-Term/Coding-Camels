"""Visualizes the probability grid as a colored heatmap in the 3D world,
visible exclusively to the heatmap window via camera masks.
"""
from panda3d.core import (
    NodePath, Geom, GeomNode, GeomTriangles, GeomVertexData,
    GeomVertexFormat, GeomVertexWriter, TransparencyAttrib, Vec4, BitMask32,
)
import numpy as np

class HeatmapVisualizer:
    def __init__(self, render, terrain, probability_map, heatmap_camera_mask):
        self.render = render
        self.terrain = terrain
        self.probability_map = probability_map
        self.heatmap_camera_mask = heatmap_camera_mask

        self.root_node = self.render.attach_new_node("HeatmapVisualizerNode")
        # Hide from main camera (bit 0) and minimap camera (bit 1), show exclusively on heatmap camera mask
        self.root_node.hide(BitMask32.bit(0))
        self.root_node.hide(BitMask32.bit(1))
        self.root_node.show(heatmap_camera_mask)

        self.cell_nodes = {}  # (col, row) -> NodePath
        self._build_heatmap()

    def _probability_to_color(self, val: float) -> Vec4:
        """Map a probability value (0.0 to ~1.0) to a heatmap color (Blue -> Cyan -> Green -> Yellow -> Red)."""
        # Clamped normalized value
        v = max(0.0, min(1.0, val))
        
        if v <= 0.0:
            return Vec4(0.1, 0.1, 0.2, 0.3)  # Inspected / Zeroed out (dark blue/gray)
        
        # Color gradient stops: Blue (0.0) -> Cyan (0.25) -> Green (0.5) -> Yellow (0.75) -> Red (1.0)
        if v < 0.25:
            t = v / 0.25
            r, g, b = 0.0, t, 1.0
        elif v < 0.5:
            t = (v - 0.25) / 0.25
            r, g, b = 0.0, 1.0, 1.0 - t
        elif v < 0.75:
            t = (v - 0.5) / 0.25
            r, g, b = t, 1.0, 0.0
        else:
            t = (v - 0.75) / 0.25
            r, g, b = 1.0, 1.0 - t, 0.0

        return Vec4(r, g, b, 0.65)  # Semi-transparent

    def _build_heatmap(self):
        grid = self.probability_map.grid
        rows = len(grid)
        cols = len(grid[0]) if rows > 0 else 0

        print(f"[HeatmapVisualizer] Building heatmap with {rows}x{cols} cells...")
        for r in range(rows):
            for c in range(cols):
                val = grid[r][c]
                bounds = self.probability_map.cell_bounds(c, r)
                if not bounds:
                    continue
                min_x, max_x, min_y, max_y = bounds
                print(f"  Cell ({c}, {r}) bounds: X[{min_x:.1f}, {max_x:.1f}] Y[{min_y:.1f}, {max_y:.1f}] val={val:.3f}")

                # Set Z to a high altitude (e.g. 500m) so they are clearly visible floating above terrain
                z_tl = 500.0
                z_tr = 500.0
                z_bl = 500.0
                z_br = 500.0

                vertex_data = GeomVertexData(
                    f"heatmap-cell-{c}-{r}", GeomVertexFormat.getV3(), Geom.UHStatic
                )
                vertex = GeomVertexWriter(vertex_data, "vertex")
                # Quad vertices: Top-Left, Top-Right, Bottom-Right, Bottom-Left
                vertex.addData3f(min_x, max_y, z_tl)
                vertex.addData3f(max_x, max_y, z_tr)
                vertex.addData3f(max_x, min_y, z_br)
                vertex.addData3f(min_x, min_y, z_bl)

                triangles = GeomTriangles(Geom.UHStatic)
                # Two triangles forming the quad
                triangles.addVertices(0, 1, 2)
                triangles.addVertices(0, 2, 3)
                triangles.closePrimitive()

                geometry = Geom(vertex_data)
                geometry.addPrimitive(triangles)
                geom_node = GeomNode(f"heatmap-geom-{c}-{r}")
                geom_node.addGeom(geometry)

                np = self.root_node.attachNewNode(geom_node)
                color = self._probability_to_color(val)
                np.setColor(color)
                np.setTransparency(TransparencyAttrib.MAlpha)
                np.setTwoSided(True)
                np.setBin("fixed", 50)
                np.setDepthWrite(False)

                self.cell_nodes[(c, r)] = np
        print(f"[HeatmapVisualizer] Successfully created {len(self.cell_nodes)} cells.")

    def update(self):
        """Refresh cell colors dynamically if probabilities change (e.g., when cells are visited or boosted)."""
        grid = self.probability_map.grid
        for (c, r), np in self.cell_nodes.items():
            if 0 <= r < len(grid) and 0 <= c < len(grid[0]):
                val = grid[r][c]
                color = self._probability_to_color(val)
                np.setColor(color)

    def destroy(self):
        if self.root_node:
            self.root_node.removeNode()
