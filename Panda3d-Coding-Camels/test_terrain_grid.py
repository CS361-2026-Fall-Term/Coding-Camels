"""Test script to generate and print a terrain height grid array using GroundHeightIndex directly."""
import sys
import os

# Ensure Panda3d-Coding-Camels is in python path
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "Panda3d-Coding-Camels")))

from panda3d.core import loadPrcFileData
loadPrcFileData("", "window-type offscreen")

from direct.showbase.ShowBase import ShowBase
from world.terrain import Terrain
import numpy as np

class TerrainGridApp(ShowBase):
    def __init__(self):
        super().__init__()
        
        # Mount Panda3d-Coding-Camels directory so loader can find assets
        from panda3d.core import Filename, VirtualFileSystem
        vfs = VirtualFileSystem.getGlobalPtr()
        vfs.mount(Filename("Panda3d-Coding-Camels"), ".", 0)
        
        print("Loading terrain...")
        self.terrain = Terrain(self.render, self.loader)
        
        lo = self.terrain._bounds_min
        hi = self.terrain._bounds_max
        print(f"Terrain bounds X: [{lo.x:.1f}, {hi.x:.1f}], Y: [{lo.y:.1f}, {hi.y:.1f}]")
        
        # Let's create a 10x10 height grid array using max_height instead of raycasting miss zeros
        resolution = 10
        xs = np.linspace(lo.x, hi.x, resolution)
        ys = np.linspace(lo.y, hi.y, resolution)
        
        grid = np.zeros((resolution, resolution))
        step_x = (hi.x - lo.x) / resolution
        step_y = (hi.y - lo.y) / resolution
        
        for i, x in enumerate(xs):
            for j, y in enumerate(ys):
                # Query max_height over a cell footprint
                h = self.terrain.ground_index.max_height(
                    x - step_x/2, y - step_y/2,
                    x + step_x/2, y + step_y/2
                )
                grid[i, j] = h if h is not None else np.nan
                
        print("\n--- Terrain Height Grid Array (10x10) using GroundHeightIndex ---")
        np.set_printoptions(precision=2, suppress=True, linewidth=120)
        print(grid)
        
        # Also print min/max height found
        print(f"\nMin height: {np.nanmin(grid):.2f}, Max height: {np.nanmax(grid):.2f}")
        
        self.userExit()

if __name__ == "__main__":
    app = TerrainGridApp()
    app.run()
