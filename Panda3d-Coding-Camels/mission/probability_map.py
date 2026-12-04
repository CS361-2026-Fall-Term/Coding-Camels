from math import sqrt
import numpy as np
from app.config import (
    TERRAIN_WIDTH,
    CELL_SWEEP_WAYPOINTS_COUNT,
)


def age_factor(age):
    """Return age-based movement potential, peaking from age 25 through 35."""
    if age <= 6:
        return 0.1
    if age < 25:
        return 0.1 + (age - 6) * (0.9 / 19)
    if age <= 35:
        return 1.0
    if age < 90:
        return 1.0 - (age - 35) * (0.8 / 55)
    return 0.2


def calculate_max_radius(age, mobility_score):
    """Return maximum movement distance in probability-grid cell units."""
    if not 1 <= age <= 100:
        raise ValueError("Age must be between 1 and 100.")
    if not 0.0 <= mobility_score <= 1.0:
        raise ValueError("Mobility score must be between 0 and 1.")
    base_radius = 5.0  # grid cells
    age_mobility_factor = age_factor(age)
    return base_radius * age_mobility_factor * mobility_score * 2


class ProbabilityMap:
    """Tracks likelihood the person is in each grid cell (10x10 over 125x125 meters)."""

    def __init__(self, terrain=None, person_data=None, last_known_coords=None,
                 age=30, mobility_score=1.0):
        width, length = 10, 10  # 10x10 grid
        half_width = TERRAIN_WIDTH / 2.0
        min_bound, max_bound = -half_width, half_width
        min_y_bound, max_y_bound = min_bound, max_bound
        if terrain and hasattr(terrain, '_bounds_min') and hasattr(terrain, '_bounds_max'):
            min_bound = terrain._bounds_min.x
            max_bound = terrain._bounds_max.x
            min_y_bound = terrain._bounds_min.y
            max_y_bound = terrain._bounds_max.y
        self._x_bounds = (min_bound, max_bound)
        self._y_bounds = (min_y_bound, max_y_bound)
        cell_width = (max_bound - min_bound) / width
        cell_height_span = (max_y_bound - min_y_bound) / length
        map_span = max(max_bound - min_bound, max_y_bound - min_y_bound)
        max_radius_cells = calculate_max_radius(age, mobility_score)
        # Convert the movement radius into the distance-decay length. A small
        # nonzero floor keeps zero mobility concentrated near the LKP without
        # dividing by zero or underflowing every cell score to zero.
        cell_size = min(cell_width, cell_height_span)
        decay_scale = max(max_radius_cells * cell_size, cell_size * 0.05)
        
        print(f"[ProbabilityMap] Initialized grid size: {width}x{length}, World bounds: X[{min_bound:.1f}, {max_bound:.1f}] Y[{min_y_bound:.1f}, {max_y_bound:.1f}] (tile span: {map_span:.1f}m)")

                # Step 1: Update ProbabilityMap.__init__ Signature & LKP Handling (forced to (0, 0) if not provided)
        if last_known_coords is not None:
            lkp_x, lkp_y = last_known_coords
        else:
            lkp_x, lkp_y = 0.0, 0.0
        self.lkp_x,   self.lkp_y = lkp_x, lkp_y
        # Step 2 & 3: Implement Robust Terrain Height Collection & Multi-Point Sub-Sampling for Roads & Buildings
        valid_heights = []
        cell_surface_map = {}
        
        ys = max_y_bound - np.arange(length) * cell_height_span  # North to South
        xs = min_bound + np.arange(width) * cell_width  # West to East
        
        for r, y in enumerate(ys):
            for c, x in enumerate(xs):
                world_x = x + 0.5 * cell_width
                world_y = y + 0.5 * cell_height_span
                
                # Fine sub-samples for roads/buildings across the cell (10x10 sub-point matrix)
                sub_xs = np.linspace(x, x + cell_width, 10)
                sub_ys = np.linspace(y, y + cell_height_span, 10)
                
                surface_type = "Terrain"
                z = None
                if terrain and hasattr(terrain, 'get_surface_info'):
                    z, _ = terrain.get_surface_info(world_x, world_y)
                elif terrain and hasattr(terrain, 'get_z'):
                    z = terrain.get_z(world_x, world_y)
                
                # Robust fallback: if z == 0.0 or z is None, query terrain.ground_index.max_height(...)
                if z == 0.0 or z is None:
                    if terrain and hasattr(terrain, 'ground_index') and hasattr(terrain.ground_index, 'max_height'):
                        z = terrain.ground_index.max_height(world_x - 6.0, world_y - 6.0, world_x + 6.0, world_y + 6.0)
                    if z is None:
                        z = 0.0
                
                road_hits = 0
                bldg_hits = 0
                for sx in sub_xs:
                    for sy in sub_ys:
                        if terrain and hasattr(terrain, 'get_surface_info'):
                            _, st = terrain.get_surface_info(sx, sy)
                        else:
                            st = "Terrain"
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

                # Step 4: Compute and Store the 4 Component Grids
        self.terrain_base_grid = np.zeros((length, width))
        self.person_decay_grid = np.zeros((length, width))
        self.road_boost_grid = np.ones((length, width))
        raw_combined_grid = np.zeros((length, width))
        
        # Find the specific cell index closest to the LKP coordinates
        closest_r, closest_c = 0, 0
        min_lkp_dist = float('inf')
        
        cell_centers = {}
        for r in range(length):
            for c in range(width):
                cell_center_x = min_bound + (c + 0.5) * cell_width
                cell_center_y = max_y_bound - (r + 0.5) * cell_height_span
                cell_centers[(r, c)] = (cell_center_x, cell_center_y)
                d = np.hypot(cell_center_x - lkp_x, cell_center_y - lkp_y)
                if d < min_lkp_dist:
                    min_lkp_dist = d
                    closest_r, closest_c = r, c

        for r in range(length):
            for c in range(width):
                z, surface_type = cell_surface_map[(r, c)]
                
                # self.terrain_base_grid: Normalized height-based scores (1.0 - normalized_height * 0.8)
                if z == 0.0:
                    base_score = 0.5
                else:
                    norm_h = max(0.0, min(1.0, (z - min_z) / z_range))
                    base_score = max(0.1, 1.0 - (norm_h * 0.8))
                self.terrain_base_grid[r, c] = base_score
                
                # Exponential distance decay from LKP
                cell_center_x, cell_center_y = cell_centers[(r, c)]
                dist = np.hypot(cell_center_x - lkp_x, cell_center_y - lkp_y)
                decay_score = np.exp(-dist / decay_scale)
                
                # If this is the closest cell to the LKP (e.g. on a corner/boundary), guarantee peak decay score
                if r == closest_r and c == closest_c:
                    decay_score = max(decay_score, 1.0)
                    
                self.person_decay_grid[r, c] = decay_score
                
                # self.road_boost_grid: Surface multipliers (1.5 for Roads, 1.3 for Buildings, 1.0 for Terrain)
                boost = 1.0
                if surface_type == "Roads":
                    boost = 1.5
                elif surface_type == "Buildings":
                    boost = 1.3
                self.road_boost_grid[r, c] = boost
                
                # Raw Combined Product
                raw_combined_grid[r, c] = base_score * decay_score * boost

        # Relative scaling: peak cell is 1.0 (Red), others decay naturally toward 0.0 (Blue)
        max_val = np.max(raw_combined_grid)
        if max_val > 1e-5:
            final_probability_grid = raw_combined_grid / max_val
        else:
            final_probability_grid = raw_combined_grid

        # Store grids as list of lists (or arrays) for seamless compatibility
        self.grid = final_probability_grid.tolist() if hasattr(final_probability_grid, 'tolist') else final_probability_grid
        self.terrain_grid = self.terrain_base_grid.tolist() if hasattr(self.terrain_base_grid, 'tolist') else self.terrain_base_grid

        np.set_printoptions(precision=3, suppress=True, linewidth=100)
        
        elevation_grid = np.zeros((length, width))
        for r in range(length):
            for c in range(width):
                z, _ = cell_surface_map[(r, c)]
                elevation_grid[r, c] = z

        # print("\n" + "="*60)
        # print(" NUMERICAL GRID 0: TERRAIN ELEVATIONS (Z heights in meters)")
        # print("="*60)
        # print(elevation_grid)

        # print("\n" + "="*60)
        # print(" CORRECTED GRID 1: TERRAIN BASE SCORES")
        # print("="*60)
        # print(self.terrain_base_grid)
        
        # print("\n" + "="*60)
        # print(" CORRECTED GRID 2: PERSON DECAY SCORES (Scaled to 125m map)")
        # print("="*60)
        # print(self.person_decay_grid)
        
        # print("\n" + "="*60)
        # print(" CORRECTED GRID 3: ROAD / BUILDING BOOST FACTORS")
        # print("="*60)
        # print(self.road_boost_grid)
        
        # print("\n" + "="*60)
        # print(" CORRECTED GRID 4: NORMALIZED FINAL PROBABILITY GRID")
        # print("="*60)
        # print(final_probability_grid)

        print("\n" + "="*60)
        print(" ASCII PROBABILITY HEATMAP (Low . -> High # / @)")
        print("="*60)
        print("     " + " ".join(f" C{c}" for c in range(width)))

        ramp = " .:-=+*#%@"
        min_v = np.min(final_probability_grid)
        max_v = np.max(final_probability_grid)
        val_range = max(1e-5, max_v - min_v)

        for r, row in enumerate(final_probability_grid):
            heatmap_row = []
            for c, val in enumerate(row):
                if val <= 0.0:
                    char = "."
                else:
                    idx = int(np.clip((val - min_v) / val_range * (len(ramp) - 1), 0, len(ramp) - 1))
                    char = ramp[idx]
                heatmap_row.append(char * 3)
            print(f"R{r}: " + " ".join(heatmap_row))
        print("="*60 + "\n")

    def probability_of(self, col, row) -> float:
        if 0 <= row < len(self.grid) and 0 <= col < len(self.grid[0]):
            return self.grid[row][col]
        return 0.0

    def remaining_cells_percent(self) -> float:
        """Percent of cells still unsearched and unexcluded (0-100).

        A cell is considered "handled" when mark_visited() or zero_cells()
        has set its probability to 0.0. All other cells count as remaining,
        including the one currently being swept.
        """
        total = len(self.grid) * len(self.grid[0])
        remaining = sum(1 for row in self.grid for v in row if v > 0.0)
        return (remaining / total) * 100.0

    def mark_visited(self, col, row) -> None:
        if 0 <= row < len(self.grid) and 0 <= col < len(self.grid[0]):
            self.grid[row][col] = 0.0

    def boost_cells(self, cells, factor: float) -> None:
        for col, row in cells:
            if 0 <= row < len(self.grid) and 0 <= col < len(self.grid[0]):
                self.grid[row][col] *= factor

    def prioritize_cells(self, cells) -> None:
        """Raise remaining cells in an operator-prioritized area to max heatmap priority."""
        for col, row in cells:
            if (0 <= row < len(self.grid) and 0 <= col < len(self.grid[0])
                    and self.grid[row][col] > 0.0):
                self.grid[row][col] = 1.0

    def zero_cells(self, cells) -> None:
        for col, row in cells:
            if 0 <= row < len(self.grid) and 0 <= col < len(self.grid[0]):
                self.grid[row][col] = 0.0

    def get_highest_probability_coords(self) -> tuple[float, float]:
        """Returns the world (x, y) coordinates of the cell with the highest probability."""
        grid_arr = np.array(self.grid)
        r, c = np.unravel_index(np.argmax(grid_arr), grid_arr.shape)
        return (r, c)

    def get_cell_sweep_waypoints(self, r, c, terrain, clearance=30.0):
        """Generates a thorough lawnmower / zig-zag waypoint sweep pattern covering the entirety of cell (r, c)."""
        width, length = 10, 10
        min_bound, max_bound = self._x_bounds
        min_y_bound, max_y_bound = self._y_bounds

        cell_width = (max_bound - min_bound) / width
        cell_height_span = (max_y_bound - min_y_bound) / length

        cell_min_x = min_bound + c * cell_width
        cell_max_y = max_y_bound - r * cell_height_span
        cell_min_y = cell_max_y - cell_height_span
        cell_max_x = cell_min_x + cell_width

        # Create a grid inside this cell based on config count
        sweep_xs = np.linspace(cell_min_x + 0.1 * cell_width, cell_max_x - 0.1 * cell_width, CELL_SWEEP_WAYPOINTS_COUNT)
        sweep_ys = np.linspace(cell_min_y + 0.1 * cell_height_span, cell_max_y - 0.1 * cell_height_span, CELL_SWEEP_WAYPOINTS_COUNT)

        waypoints = []
        for i, y in enumerate(sweep_ys):
            # Alternate directions for lawnmower zig-zag pattern
            row_xs = sweep_xs if i % 2 == 0 else reversed(sweep_xs)
            for x in row_xs:
                z = terrain.get_z(x, y) if terrain else 0.0
                waypoints.append((x, y, z + clearance))

        return waypoints

    def sample_person_position(self) -> tuple[float, float]:
        """Samples a person position randomly from cells with probability greater than 0.1, heavily weighted by the probability grid."""
        grid_arr = np.array(self.grid)
        flat_probs = grid_arr.flatten()
        
        # Zero out any cell whose probability is <= 0.1 (so only cells > 0.1 can be chosen)
        valid_mask = flat_probs > 0.1
        if not np.any(valid_mask):
            # Fallback if all cells are <= 0.1
            valid_mask = np.ones_like(flat_probs, dtype=bool)
            
        filtered_probs = np.where(valid_mask, flat_probs, 0.0)
        
        # Apply power exponent to weight towards higher probability cells among valid ones
        weighted_probs = np.power(filtered_probs, 8.0)
        prob_sum = np.sum(weighted_probs)
        if prob_sum <= 0:
            weighted_probs = valid_mask.astype(float)
            weighted_probs /= np.sum(weighted_probs)
        else:
            weighted_probs /= prob_sum
            
        chosen_idx = np.random.choice(len(flat_probs), p=weighted_probs)
        r, c = divmod(chosen_idx, grid_arr.shape[1])
        
        width, length = 10, 10
        min_bound, max_bound = self._x_bounds
        min_y_bound, max_y_bound = self._y_bounds
        cell_width = (max_bound - min_bound) / width
        cell_height_span = (max_y_bound - min_y_bound) / length
        
        cell_min_x = min_bound + c * cell_width
        cell_max_y = max_y_bound - r * cell_height_span
        cell_min_y = cell_max_y - cell_height_span
        
        person_x = np.random.uniform(cell_min_x, cell_min_x + cell_width)
        person_y = np.random.uniform(cell_min_y, cell_max_y)
        
        return (person_x, person_y)
    
    def cells_in_bounds(self, min_x, max_x, min_y, max_y, min_overlap=0.25):
        """(col, row) of every cell overlapping the rectangle by at least
        `min_overlap` (fraction of the cell's area)."""
        width, length = 10, 10
        x0, x1 = self._x_bounds
        y0, y1 = self._y_bounds
        cw = (x1 - x0) / width
        ch = (y1 - y0) / length

        cells = []
        for r in range(length):
            cell_max_y = y1 - r * ch              # row 0 is the north edge
            cell_min_y = cell_max_y - ch
            oy = min(max_y, cell_max_y) - max(min_y, cell_min_y)
            if oy <= 0:
                continue
            for c in range(width):
                cell_min_x = x0 + c * cw
                ox = min(max_x, cell_min_x + cw) - max(min_x, cell_min_x)
                if ox <= 0:
                    continue
                if (ox * oy) / (cw * ch) >= min_overlap:
                    cells.append((c, r))
        return cells

    def cell_bounds(self, col, row):
        """World (min_x, max_x, min_y, max_y) of one cell. Row 0 is north."""
        width, length = 10, 10
        x0, x1 = self._x_bounds
        y0, y1 = self._y_bounds
        cw = (x1 - x0) / width
        ch = (y1 - y0) / length
        min_x = x0 + col * cw
        max_y = y1 - row * ch
        return (min_x, min_x + cw, max_y - ch, max_y)
