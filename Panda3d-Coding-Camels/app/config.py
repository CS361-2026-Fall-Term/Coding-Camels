"""Application-wide constants. Imports nothing from this codebase."""
import random
# ----------------------------------------------------------------------
# Primary Camera
# ----------------------------------------------------------------------
CAMERA_OFFSET = (0, -50, 15)  # (x, y, z) relative to drone. (Left/Right, Forward/Back, Above/Below)

# ----------------------------------------------------------------------
# Drone
# ----------------------------------------------------------------------
STARTING_POSITION = [0, 0, 0]
DRONE_SCALE = 0.5


# ----------------------------------------------------------------------
# Waypoints
# ----------------------------------------------------------------------
# World units above terrain that every snapped waypoint flies at.
# See world/terrain.py::Terrain.snapped_waypoint.
TERRAIN_CLEARANCE = 100.0


# ----------------------------------------------------------------------
# Missing person
# ----------------------------------------------------------------------
# Randomized at import time. Change to fixed coordinates for repeatable
# test runs (e.g. PERSON_X_POSITION = 50).
PERSON_X_POSITION = random.randint(-200, 200)
PERSON_Y_POSITION = random.randint(-200, 200)

# ----------------------------------------------------------------------
# Sensor / First-Person Camera
# ----------------------------------------------------------------------
# Far plane for the detection lens. Controls:
#   - frustum broadphase extent (detection range)
#   - first-person render far plane
#   - frustum wireframe far rectangle
# Keep an eye on perf if you push this past ~1000 — the LIDAR scene traversal
# cost for corner raycasts is the same, but distant candidates now qualify
# for tests.

# TODO: zoom increase far?
FIRST_PERSON_FAR = 100.0 
