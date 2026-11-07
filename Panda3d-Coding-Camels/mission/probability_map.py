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

        # 1. Collect heights across all cells to normalize terrain values between 0.1 and 1.0
        raw_heights = []
        cell_heights_map = {}
        for y in range(length):
            for x in range(width):
                world_x = min_x + (x + 0.5) * cell_width
                world_y = min_y + (y + 0.5) * cell_height_span
                cell_z = terrain.get_z(world_x, world_y) if terrain else 0.0
                cell_heights_map[(x, y)] = cell_z
                raw_heights.append(cell_z)

        min_z = min(raw_heights) if raw_heights else 0.0
        max_z = max(raw_heights) if raw_heights else 1.0
        z_range = max(1.0, max_z - min_z)

        # Build normalized terrain grid (Lowest points = 1.0, Highest peaks = 0.1)
        terrain_grid = [[1.0 for x in range(width)] for y in range(length)]
        for y in range(length):
            for x in range(width):
                cell_z = cell_heights_map[(x, y)]
                normalized_height = (cell_z - min_z) / z_range
                base_score = max(0.1, 1.0 - (normalized_height * 0.9))
                terrain_grid[y][x] = base_score

        self.terrain_grid = terrain_grid

        # 2. Defaults for person data and LKP
        if person_data is None:
            person_data = {'age': 20, 'mobility': 0.8}
        if last_known_coords is None:
            last_known_coords = (0.0, 0.0, 0.0)

        # Map LKP world coordinates to 10x10 grid indices using actual terrain bounds
        lkp_x, lkp_y = last_known_coords[0], last_known_coords[1]
        
        norm_x = (lkp_x - min_x) / (max_x - min_x)
        norm_y = (lkp_y - min_y) / (max_y - min_y)
        
        target_cell_x = int(norm_x * width)
        target_cell_y = int((1.0 - norm_y) * length)
        
        target_cell_x = max(0, min(width - 1, target_cell_x))
        target_cell_y = max(0, min(length - 1, target_cell_y))

        age = person_data['age']
        mobility_score = person_data['mobility']
        max_radius = max(2.0, calculate_max_radius(age, mobility_score))

        # 3. Combine Distance Decay (LKP) + Terrain Weight with a 0.1 minimum floor
        person_grid = [[0.1 for x in range(width)] for y in range(length)]
        for y in range(length):
            for x in range(width):
                distance = sqrt((x - target_cell_x)**2 + (y - target_cell_y)**2)
                if distance <= max_radius:
                    distance_weight = 1.0 - (distance / max_radius)
                    terrain_weight = terrain_grid[y][x]
                    # Blend them together, bounded by a minimum floor of 0.1
                    person_grid[y][x] = max(0.1, distance_weight * terrain_weight)
                else:
                    person_grid[y][x] = 0.1

        self.grid = person_grid

        print(f"--- 10x10 Probability Grid (Combined LKP + Normalized Terrain) | LKP Cell: ({target_cell_x}, {target_cell_y}) ---")
        for row in self.grid:
            print([round(val, 3) for val in row])
        print("-------------------------------------------------------------------------------------------------------------")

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