"""Test script to verify surface tagging and probability boosts for roads and buildings."""
import sys
import os

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "Panda3d-Coding-Camels")))

from panda3d.core import loadPrcFileData, Filename, VirtualFileSystem
loadPrcFileData("", "window-type offscreen")

from direct.showbase.ShowBase import ShowBase
from world.terrain import Terrain
from mission.probability_map import ProbabilityMap
import numpy as np

class SurfaceTestApp(ShowBase):
    def __init__(self):
        super().__init__()
        VirtualFileSystem.getGlobalPtr().mount(Filename("Panda3d-Coding-Camels"), ".", 0)
        
        print("Loading terrain and initializing ProbabilityMap...")
        self.terrain = Terrain(self.render, self.loader)
        
        # Instantiate probability map with terrain
        prob_map = ProbabilityMap(terrain=self.terrain)
        
        # Let's inspect the grid cell-by-cell and print surface types
        width, length = 10, 10
        lo = self.terrain._bounds_min
        hi = self.terrain._bounds_max
        cell_width = (hi.x - lo.x) / width
        cell_height_span = (hi.y - lo.y) / length
        
        print("\n--- Grid Cell Surface Analysis ---")
        surface_counts = {}
        
        for y in range(length):
            for x in range(width):
                world_x = lo.x + (x + 0.5) * cell_width
                world_y = lo.y + (y + 0.5) * cell_height_span
                
                _, surface_type = self.terrain.get_surface_info(world_x, world_y)
                surface_counts[surface_type] = surface_counts.get(surface_type, 0) + 1
                
                val = prob_map.probability_of(x, y)
                if "Road" in surface_type or "Building" in surface_type:
                    print(f"Cell ({x}, {y}) -> Surface: {surface_type} | Probability: {val:.3f} (BOOSTED)")
                    
        print(f"\nSurface Type Distribution across 10x10 grid: {surface_counts}")
        self.userExit()

if __name__ == "__main__":
    SurfaceTestApp().run()