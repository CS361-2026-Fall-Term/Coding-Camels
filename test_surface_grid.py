"""Test script with corrected numerical grid calculations and smooth high-res road visualization."""
import sys
import os

sys.path.insert(0, os.path.abspath("Panda3d-Coding-Camels"))

from panda3d.core import loadPrcFileData, Filename, VirtualFileSystem, getModelPath
loadPrcFileData("", "window-type onscreen")
loadPrcFileData("", "win-size 1280 720")

vfs = VirtualFileSystem.getGlobalPtr()
vfs.mount(Filename("Panda3d-Coding-Camels"), ".", 0)
getModelPath().appendDirectory("Panda3d-Coding-Camels")

from direct.showbase.ShowBase import ShowBase
from world.terrain import Terrain
from app.config import PERSON_X_POSITION, PERSON_Y_POSITION
import numpy as np

class CorrectedGridTestApp(ShowBase):
    def __init__(self):
        super().__init__()
        
        print("Loading terrain and computing corrected numerical grids...")
        self.terrain = Terrain(self.render, self.loader)
        
        # Position camera directly overhead, looking straight down (face down)
        self.disableMouse()
        self.camera.setPos(0, 0, 150)
        self.camera.lookAt(0, 0, 0)
        self.camera.setHpr(0, -90, 0)
        
        width, length = 10, 10
        min_bound, max_bound = -62.5, 62.5
        cell_width = (max_bound - min_bound) / width
        cell_height_span = (max_bound - min_bound) / length
        
        # Force LKP (Last Known Position) to be exactly (0, 0)
        lkp_x, lkp_y = 0.0, 0.0
        print(f"Operational bounds: X & Y [{min_bound}, {max_bound}]")
        print(f"Person LKP forced to: ({lkp_x}, {lkp_y})")
        
        # 1. Collect valid heights across all cells using ground_index fallback for 0.0 values
        valid_heights = []
        cell_surface_map = {}
        
        sample_min, sample_max = -61.0, 61.0
        ys = np.linspace(sample_max, sample_min, length)  # North to South
        xs = np.linspace(sample_min, sample_max, width)   # West to East
        
        for r, y in enumerate(ys):
            for c, x in enumerate(xs):
                world_x = x + 0.5 * cell_width
                world_y = y + 0.5 * cell_height_span
                
                # Check fine sub-samples for roads/buildings across the cell
                sub_xs = np.linspace(x, x + cell_width, 10)
                sub_ys = np.linspace(y, y + cell_height_span, 10)
                
                surface_type = "Terrain"
                z, _ = self.terrain.get_surface_info(world_x, world_y)
                
                # If z is 0.0 or missed, query ground_index directly to get true terrain elevation
                if z == 0.0 or z is None:
                    z = self.terrain.ground_index.max_height(world_x - 6.0, world_y - 6.0, world_x + 6.0, world_y + 6.0)
                    if z is None:
                        z = 0.0
                
                road_hits = 0
                bldg_hits = 0
                for sx in sub_xs:
                    for sy in sub_ys:
                        _, st = self.terrain.get_surface_info(sx, sy)
                        if st == "Roads":
                            road_hits += 1
                        elif st == "Buildings":
                            bldg_hits += 1
                            
                if road_hits >= 3:
                    surface_type = "Roads"
                elif bldg_hits >= 3:
                    surface_type = "Buildings"
                        
                cell_surface_map[(r, c)] = (z, surface_type)
                if z != 0.0:
                    valid_heights.append(z)

        min_z = min(valid_heights) if valid_heights else 0.0
        max_z = max(valid_heights) if valid_heights else 1.0
        z_range = max(1.0, max_z - min_z)

        # -------------------------------------------------------------
        # HIGH-RESOLUTION SMOOTH ROAD VISUALIZATION (Restored continuous winding lines)
        # -------------------------------------------------------------
        print("Spawning high-resolution smooth road markers in 3D scene...")
        fine_xs = np.linspace(-62.5, 62.5, 100)
        fine_ys = np.linspace(-62.5, 62.5, 100)
        for fy in fine_ys:
            for fx in fine_xs:
                fz, fst = self.terrain.get_surface_info(fx, fy)
                if fst == "Roads":
                    marker = self.loader.loadModel("models/smiley")
                    if marker:
                        marker.reparentTo(self.render)
                        marker.setPos(fx, fy, fz + 0.2)
                        marker.setScale(0.6)
                        marker.setColor(1, 0, 0, 1)  # Red for roads

        # -------------------------------------------------------------
        # BUILD THE 4 CORRECTED NUMERICAL GRIDS
        # -------------------------------------------------------------
        terrain_base_grid = np.zeros((length, width))
        person_decay_grid = np.zeros((length, width))
        road_boost_grid = np.ones((length, width))
        raw_combined_grid = np.zeros((length, width))
        
        for r in range(length):
            for c in range(width):
                z, surface_type = cell_surface_map[(r, c)]
                
                # Grid 1: Terrain Base Score (robust normalization)
                if z == 0.0:
                    base_score = 0.5
                else:
                    norm_h = max(0.0, min(1.0, (z - min_z) / z_range))
                    base_score = max(0.1, 1.0 - (norm_h * 0.8))
                terrain_base_grid[r, c] = base_score
                
                # Grid 2: Person Proximity / Decay Score (relative to LKP at 0, 0)
                cell_center_x = min_bound + (c + 0.5) * cell_width
                cell_center_y = max_bound - (r + 0.5) * cell_height_span
                dist = np.hypot(cell_center_x - lkp_x, cell_center_y - lkp_y)
                decay_score = max(0.1, np.exp(-dist / 35.0))
                person_decay_grid[r, c] = decay_score
                
                # Grid 3: Road & Building Boost Factor
                boost = 1.0
                if surface_type == "Roads":
                    boost = 1.5
                elif surface_type == "Buildings":
                    boost = 1.3
                road_boost_grid[r, c] = boost
                
                # Raw Combined Product
                raw_combined_grid[r, c] = base_score * decay_score * boost

        # Grid 4: Scale Final Probability strictly between 0.1 and 1.0 via Min-Max scaling
        raw_min = np.min(raw_combined_grid)
        raw_max = np.max(raw_combined_grid)
        raw_range = max(1e-5, raw_max - raw_min)
        final_probability_grid = 0.1 + 0.9 * ((raw_combined_grid - raw_min) / raw_range)

        # -------------------------------------------------------------
        # PRINT CORRECTED NUMERICAL MATRICES TO CONSOLE
        # -------------------------------------------------------------
        np.set_printoptions(precision=3, suppress=True, linewidth=100)
        
        elevation_grid = np.zeros((length, width))
        for r in range(length):
            for c in range(width):
                z, _ = cell_surface_map[(r, c)]
                elevation_grid[r, c] = z

        print("\n" + "="*60)
        print(" NUMERICAL GRID 0: TERRAIN ELEVATIONS (Z heights in meters)")
        print("="*60)
        print(elevation_grid)

        print("\n" + "="*60)
        print(" CORRECTED GRID 1: TERRAIN BASE SCORES")
        print("="*60)
        print(terrain_base_grid)
        
        print("\n" + "="*60)
        print(" CORRECTED GRID 2: PERSON DECAY SCORES (Scaled to 125m map)")
        print("="*60)
        print(person_decay_grid)
        
        print("\n" + "="*60)
        print(" CORRECTED GRID 3: ROAD / BUILDING BOOST FACTORS")
        print("="*60)
        print(road_boost_grid)
        
        print("\n" + "="*60)
        print(" CORRECTED GRID 4: NORMALIZED FINAL PROBABILITY GRID")
        print("="*60)
        print(final_probability_grid)
        
        # -------------------------------------------------------------
        # PRINT ASCII HEATMAP
        # -------------------------------------------------------------
        print("\n" + "="*60)
        print(" ASCII PROBABILITY HEATMAP (Low . -> High # / @)")
        print("="*60)
        
        ramp = " .:-=+*#%@"
        for row in final_probability_grid:
            heatmap_row = []
            for val in row:
                idx = int(np.clip((val - np.min(final_probability_grid)) / (max(1e-5, np.max(final_probability_grid) - np.min(final_probability_grid))) * (len(ramp) - 1), 0, len(ramp) - 1))
                heatmap_row.append(ramp[idx] * 3)
            print(" ".join(heatmap_row))
        print("="*60 + "\n")
        
        print("3D Window is open! Inspect the smooth winding red road lines while viewing the corrected matrices.")

if __name__ == "__main__":
    CorrectedGridTestApp().run()