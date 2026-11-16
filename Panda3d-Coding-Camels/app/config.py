"""Application-wide constants. Imports nothing from this codebase."""
import random

# ----------------------------------------------------------------------
# Drone
# ----------------------------------------------------------------------
STARTING_POSITION = [-120.0, -120.0, 50.0]
DRONE_SCALE = 0.5

DRONE_MOVE_SPEED = 20.0        # units/sec, horizontal flight
DRONE_ALTITUDE_SPEED = 12.0    # units/sec, vertical climb/descend
DRONE_YAW_SPEED = 90.0         # deg/sec, rotation

# Mission time budget in seconds. If the drone doesn't find the person
# before this elapses, the mission ends with a "timeout" failure.
MISSION_TIME_BUDGET = 600.0

# ----------------------------------------------------------------------
# Waypoints & Search
# ----------------------------------------------------------------------
# World units above terrain that every snapped waypoint flies at.
# See world/terrain.py::Terrain.snapped_waypoint.
CELL_SWEEP_WAYPOINTS_COUNT = 5  # Number of sweep points per axis in a cell (e.g., 5x5 grid)
SENSOR_RANGE = 30.0  # Fixed sensor / lidar detection range in world units (meters)
RAIN_SENSOR_RANGE_FACTOR = 0.5  # Reduce sensor detection range by half during rain

# Waypoints / Altitude
# ----------------------------------------------------------------------
# Default target AGL (above ground level) for waypoints and the drone's
# lower clamp. Operator can adjust at runtime via the UI.
DEFAULT_DRONE_AGL = 30.0

WAYPOINT_REACHED_RADIUS = 2.0

# Minimum operator-settable AGL. Below this, the input is rejected with a
# HUD error rather than being clamped (so the operator knows they asked
# for something invalid).
MIN_OPERATOR_AGL = 5.0
MAX_OPERATOR_AGL = 100.0

# ----------------------------------------------------------------------
# Terrain
# ----------------------------------------------------------------------
TERRAIN_SCALE = 8.0  # OBJ terrain exports are 1/8 scale; restore real meter dimensions.
TERRAIN_WIDTH = TERRAIN_SCALE * 62.5  # Legacy 1 km asset width; selected terrain bounds take precedence.
# ----------------------------------------------------------------------
# Missing person
# ----------------------------------------------------------------------
# Randomized at import time. Change to fixed coordinates for repeatable
# test runs (e.g. PERSON_X_POSITION = 50).
PERSON_X_POSITION = 0.0
PERSON_Y_POSITION = 0.0

# ----------------------------------------------------------------------
# Default route
# ----------------------------------------------------------------------
# Starting patrol waypoints (x, y), used to seed the drone's queue on
# launch. Z is determined by the operator's AGL at runtime. The final
# waypoint is the person's location so the drone's initial flight ends
# near the target — test scaffolding; replaced by search-planner output
# when the mission layer lands.
DEFAULT_ROUTE_XY = (
    (50, 50),
    (50, -50),
    (-50, -50),
    (-50, 50),
    (PERSON_X_POSITION, PERSON_Y_POSITION),
)

# ----------------------------------------------------------------------
# Chase Camera
# ----------------------------------------------------------------------
CAMERA_OFFSET = (0, -50, 15)  # (x, y, z) relative to drone. (Left/Right, Forward/Back, Above/Below)

# ----------------------------------------------------------------------
# Sensor / First-Person Camera
# ----------------------------------------------------------------------
# Far plane for the detection lens. Controls detection range, first-person
# render distance, and frustum wireframe extent.
FIRST_PERSON_FAR = 30.0

# Default resting pitch of the detection camera in degrees.
# -90.0 means straight down (nadir). The operator can still aim
# up to +30 with the arrow keys, but the camera will return to
# this angle when auto-aim is on and the keys are released.
DEFAULT_SENSOR_PITCH = -45.0

# Starting FOV for the detection lens (vertical degrees). The operator can
# zoom in/out at runtime; this is the value they start at, and the value
# the sensor returns to only if something resets it explicitly.
DEFAULT_SENSOR_FOV = 30.0

# How fast (deg/s) the sensor aim drifts back to its default
# (drone heading, 45° down) after the operator releases the arrow keys.
# 180 = twice the drone's yaw rate, so the sensor can catch up to a turning
# drone even at full yaw speed. Higher = snappier, lower = more sluggish.
SENSOR_RETURN_SPEED = 180.0

PRIORITY_BOOST = 3.0
