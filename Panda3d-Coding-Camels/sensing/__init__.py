"""Sensors: LIDAR rays and person detection.

A pure sensor layer. It reads scene state, fires collision tests, and
returns Detection objects. It does NOT plan, does NOT move the drone,
and does NOT touch UI.

Responsibilities:
  - Fire LIDAR rays along the forward corridor.
  - Fire person-detection cones downward.
  - Classify hits by object_type.
  - Return Detection data to the caller.

Import rules:
  - MAY import: world/, app.config, app.events (for future event emission).
  - MAY NOT import: flight/, mission/, ui/.
  - IMPORTED BY: flight/, mission/, ui/ (for visualization injection),
                app.app (for construction).

Key files:
  lidar.py         — LidarController: rays, queue, Detection dataclass,
                     forward-corridor scan, person cone scan, pose helpers.
  helpers.py       — Pure helpers shared across layers: get_object_bounds,
                     get_obstacle_detections, extract_obstacle_info.

Design note:
  Sensors return data — they do not interpret it. A hit on a node tagged
  "person" is a Detection(object_type="person"), not a "PersonDetected
  event." Interpretation (event emission, avoidance reactions) is
  mission-layer policy, not sensor output.
"""
