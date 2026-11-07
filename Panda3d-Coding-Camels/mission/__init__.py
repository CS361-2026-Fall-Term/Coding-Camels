"""Mission layer: policy, search, guidance, and review.

Currently stubbed. Most classes have method signatures with NotImplementedError
so the composition root can import them without crashing, but the behavior
depends on team design decisions (search algorithm, state machine, probability
model). MissionLog is fully implemented — it's event subscription and a list.

Responsibilities:
  - Own the mission state machine (IDLE / SEARCHING / FOUND / COMPLETED / REVIEW).
  - Interpret Detection objects into mission events (PersonDetected, etc.).
  - Track search probability over the grid (probability_map).
  - Choose the next waypoint for the drone (search_planner).
  - Receive and apply human guidance (guidance).
  - Record events for post-mission review (mission_log).

Import rules:
  - MAY import: flight/, sensing/, world/, app.config, app.events.
  - MAY NOT import: ui/, app.app.
  - IMPORTED BY: ui/ (for review_view, guidance_panel), app.app.

Key files:
  mission_controller.py — MissionController: the state machine.
  mission_log.py        — MissionLog: subscribes to events, records for KR-11.
  scenario.py           — ScenarioConfig: mission input (person, LKP, budget).
  probability_map.py    — ProbabilityMap over TerrainGrid (KR-03, KR-04).
  search_planner.py     — SearchPlanner: prob map → next waypoint (KR-06).
  detectability.py      — DetectabilityModel: confirm a person detection (KR-05).
  guidance.py           — GuidanceProcessor: human-in-the-loop (KR-09, KR-10).

Design note:
  mission/ is the only layer allowed to emit events. All "something happened"
  announcements originate here or App emits on mission's behalf. The bus is
  how mission notifies ui/ without importing it — mission never calls into
  HUD or ReviewView directly.
"""
