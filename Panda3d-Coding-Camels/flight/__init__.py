"""Flight: drone motion, waypoint following, and local avoidance.

Owns the drone's physical state and the decision loop that moves it
between waypoints. Reads from sensing and world; does NOT decide where
to go (that's mission's job) and does NOT render (that's ui's job).

Responsibilities:
  - Hold the drone model, position, and manual-input state.
  - Follow waypoints with heading alignment (rotate, then translate).
  - Plan and execute avoidance maneuvers around obstacles.
  - Report what happened each tick via NavigationResult.

Import rules:
  - MAY import: sensing/, world/, app.config, app.events.
  - MAY NOT import: mission/, ui/, app.app.
  - IMPORTED BY: mission/, ui/, app.app.

Key files:
  drone.py         — Drone: model, _keys, movement primitives, waypoint queue.
  navigation.py    — NavigationController: per-frame orchestrator,
                     set_goal, update_route, tick. Returns NavigationResult.
  avoidance.py     — AvoidancePlanner: visibility graph, path planning,
                     avoidance maneuver execution.
  movement.py      — move_toward: shared "rotate then translate" primitive.

Design note:
  flight/ does not emit mission events. When the drone reaches a waypoint,
  NavigationController returns NavigationResult.GOAL_REACHED; the mission
  layer (or App in the interim) translates that into a WaypointReached
  event. Keeping the layer event-free makes it unit-testable without a bus.
"""
