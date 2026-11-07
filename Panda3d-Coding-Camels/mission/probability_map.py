from math import sqrt


def calculate_max_radius(age, mobility_score):
    base_radius = 5.0  # Max grid cells
    
    # U-shaped or peak-at-adulthood curve:
    # - Age 0-6 (toddlers): very low mobility radius (~0.1)
    # - Age 25-35 (adults): peak mobility (1.0)
    # - Age 90+ (seniors): low mobility (~0.2)
    if age <= 6:
        age_factor = 0.1
    else:
        age_factor = max(0.2, 1.0 - ((age - 10) / 90.0))

    return base_radius * age_factor * mobility_score * 2


class ProbabilityMap:
    """Tracks likelihood the person is in each grid cell (10x10 over 125x125 meters)."""

    def __init__(self, terrain=None, person_data=None, last_known_coords=None):
        width, length = 10, 10  # 10x10 grid
        terrain_size = 125.0    # 125 meters total width/length
        cell_size = terrain_size / width  # 12.5 meters per cell

        min_x, min_y, max_x, max_y = -62.5, -62.5, 62.5, 62.5
        if terrain and hasattr(terrain, '_bounds_min') and hasattr(terrain, '_bounds_max'):
            min_x, min_y = terrain._bounds_min.x, terrain._bounds_min.y
            max_x, max_y = terrain._bounds_max.x, terrain._bounds_max.y

        cell_width = (max_x - min_x) / width
        cell_height_span = (max_y - min_y) / length

                # 1. Collect heights and surface types across all cells
        raw_heights = []
        cell_data_map = {}
        for y in range(length):
            for x in range(width):
                world_x = min_x + (x + 0.5) * cell_width
                world_y = min_y + (y + 0.5) * cell_height_span
                
                if terrain and hasattr(terrain, 'get_surface_info'):
                    cell_z, surface_type = terrain.get_surface_info(world_x, world_y)
                else:
                    cell_z = terrain.get_z(world_x, world_y) if terrain else 0.0
                    surface_type = "Terrain"
                    
                cell_data_map[(x, y)] = (cell_z, surface_type)
                raw_heights.append(cell_z)

        min_z = min(raw_heights) if raw_heights else 0.0
        max_z = max(raw_heights) if raw_heights else 1.0
        z_range = max(1.0, max_z - min_z)

        # Build normalized terrain grid and apply explicit surface bonuses
        terrain_grid = [[1.0 for x in range(width)] for y in range(length)]
        for y in range(length):
            for x in range(width):
                world_x = min_x + (x + 0.5) * cell_width
                world_y = min_y + (y + 0.5) * cell_height_span
                
                # Get exact height and surface type from terrain
                if terrain and hasattr(terrain, 'get_surface_info'):
                    cell_z, surface_type = terrain.get_surface_info(world_x, world_y)
                else:
                    cell_z, surface_type = (terrain.get_z(world_x, world_y) if terrain else 0.0), "Terrain"

                normalized_height = (cell_z - min_z) / z_range
                base_score = max(0.1, 1.0 - (normalized_height * 0.9))

                # Explicit bonuses based on exact OBJ node tags (roads/buildings)
                if "Roads" in surface_type:
                    base_score *= 1.5   # 50% explicit boost for roads
                elif "Buildings" in surface_type:
                    base_score *= 1.3   # 30% explicit boost for buildings

                terrain_grid[y][x] = min(2.0, base_score)

        self.terrain_grid = terrain_grid

        # 2. Pure terrain-only grid (no person data / LKP distance decay)
        self.grid = [[max(0.1, terrain_grid[y][x]) for x in range(width)] for y in range(length)]

        print("--- 10x10 Probability Grid (Terrain + Tagged Roads/Buildings Boost) ---")
        for row in self.grid:
            print([round(val, 3) for val in row])
        print("---------------------------------------------------------")

    def probability_of(self, col, row) -> float:
        if 0 <= row < len(self.grid) and 0 <= col < len(self.grid[0]):
            return self.grid[row][col]
        return 0.0

    def mark_visited(self, col, row) -> None:
        if 0 <= row < len(self.grid) and 0 <= col < len(self.grid[0]):
            self.grid[row][col] = 0.0

    def boost_cells(self, cells, factor: float) -> None:
        for col, row in cells:
            if 0 <= row < len(self.grid) and 0 <= col < len(self.grid[0]):
                self.grid[row][col] *= factor

    def zero_cells(self, cells) -> None:
        for col, row in cells:
            if 0 <= row < len(self.grid) and 0 <= col < len(self.grid[0]):
                self.grid[row][col] = 0.0