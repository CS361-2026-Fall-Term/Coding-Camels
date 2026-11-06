"""Application-wide constants. Imports nothing from this codebase."""
import random


# ----------------------------------------------------------------------
# Drone
# ----------------------------------------------------------------------
STARTING_POSITION = [0, 0, 0]


# ----------------------------------------------------------------------
# Waypoints
# ----------------------------------------------------------------------
# World units above terrain that every snapped waypoint flies at.
# See world/terrain.py::Terrain.snapped_waypoint.
TERRAIN_CLEARANCE = 30.0


# ----------------------------------------------------------------------
# Missing person
# ----------------------------------------------------------------------
# Randomized at import time. Change to fixed coordinates for repeatable
# test runs (e.g. PERSON_X_POSITION = 50).
PERSON_X_POSITION = random.randint(-200, 200)
PERSON_Y_POSITION = random.randint(-200, 200)
