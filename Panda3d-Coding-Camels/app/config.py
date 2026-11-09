"""Application-wide constants. Imports nothing from this codebase."""
import random
# ----------------------------------------------------------------------
# Primary Camera
# ----------------------------------------------------------------------
CAMERA_OFFSET = (0, -30, 10)  # (x, y, z) relative to drone. (Left/Right, Forward/Back, Above/Below)

# ----------------------------------------------------------------------
# Drone
# ----------------------------------------------------------------------
STARTING_POSITION = [-120.0, -120.0, 50.0]
DRONE_SCALE = 0.5


# ----------------------------------------------------------------------
# Waypoints & Search
# ----------------------------------------------------------------------
# World units above terrain that every snapped waypoint flies at.
# See world/terrain.py::Terrain.snapped_waypoint.
TERRAIN_CLEARANCE = 10.0  # World units above terrain that every snapped waypoint flies at.
CELL_SWEEP_WAYPOINTS_COUNT = 5  # Number of sweep points per axis in a cell (e.g., 5x5 grid)
SENSOR_RANGE = 30.0  # Fixed sensor / lidar detection range in world units (meters)


# ----------------------------------------------------------------------
# Terrain
# ----------------------------------------------------------------------
TERRAIN_SCALE = 5.0  # Scale factor applied to the terrain model
TERRAIN_WIDTH = TERRAIN_SCALE * 62.5  # World units (meters) of the terrain model's width
# ----------------------------------------------------------------------
# Missing person
# ----------------------------------------------------------------------
# Randomized at import time. Change to fixed coordinates for repeatable
# test runs (e.g. PERSON_X_POSITION = 50).
PERSON_X_POSITION = 0.0
PERSON_Y_POSITION = 0.0
