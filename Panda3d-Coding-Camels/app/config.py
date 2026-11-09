"""Application-wide constants. Imports nothing from this codebase."""
import random

# ----------------------------------------------------------------------
# Drone
# ----------------------------------------------------------------------
STARTING_POSITION = [0, 0, 0]
DRONE_SCALE = 0.5

DRONE_MOVE_SPEED = 12.0        # units/sec, horizontal flight
DRONE_ALTITUDE_SPEED = 12.0    # units/sec, vertical climb/descend
DRONE_YAW_SPEED = 90.0         # deg/sec, rotation

# ----------------------------------------------------------------------
# Waypoints / Altitude
# ----------------------------------------------------------------------
# Default target AGL (above ground level) for waypoints and the drone's
# lower clamp. Operator can adjust at runtime via the UI.
DEFAULT_DRONE_AGL = 30.0

WAYPOINT_REACHED_RADIUS = 2.0

# Legacy: waypoint snapping constant. Deprecated in favor of
# DEFAULT_DRONE_AGL. Kept temporarily until the refactor completes.
TERRAIN_CLEARANCE = 100.0

# ----------------------------------------------------------------------
# Missing person
# ----------------------------------------------------------------------
# Randomized at import time. Change to fixed coordinates for repeatable
# test runs (e.g. PERSON_X_POSITION = 50).
PERSON_X_POSITION = random.randint(-200, 200)
PERSON_Y_POSITION = random.randint(-200, 200)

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
FIRST_PERSON_FAR = 200.0

# Starting FOV for the detection lens (vertical degrees). The operator can
# zoom in/out at runtime; this is the value they start at, and the value
# the sensor returns to only if something resets it explicitly.
DEFAULT_SENSOR_FOV = 30.0

# How fast (deg/s) the sensor aim drifts back to its default
# (drone heading, 45° down) after the operator releases the arrow keys.
# 180 = twice the drone's yaw rate, so the sensor can catch up to a turning
# drone even at full yaw speed. Higher = snappier, lower = more sluggish.
SENSOR_RETURN_SPEED = 30.0
