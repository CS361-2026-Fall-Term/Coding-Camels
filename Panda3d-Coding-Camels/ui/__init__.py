"""Operator interface: HUD, widgets, and sensor visualizations.

Everything the operator sees and interacts with. Display-only — no game
logic. Reads state from other layers, subscribes to events, and constructs
widgets. Does NOT drive the drone, does NOT run sensors, does NOT change
mission state directly (uses events for that).

Responsibilities:
  - HUD text (instructions, status, destination, queue, person-found banner).
  - Waypoint marker spheres (yellow = current, green = pending).
  - Waypoint entry widget (DirectEntry + DirectButton).
  - Minimap (second window + camera).
  - Sensor visualizations (LIDAR corridor wireframe, person cone fill,
    soon: two-sphere proximity/coverage visuals).
  - Event feed, review view, guidance panel (when implemented).

Import rules:
  - MAY import: mission/, flight/, world/, app.config, app.events.
  - MAY NOT import: sensing/ (use events + polling instead), app.app.
  - IMPORTED BY: app.app only.

Key files:
  hud.py                  — All on-screen text + DroneLabel.
  minimap.py              — Second window + camera.
  lidar_corridor_visual.py — LIDAR corridor wireframe box.
  person_cone_visual.py   — Person detection cone fill + outline.
  waypoint_markers.py     — Marker spheres for queued waypoints.
  waypoint_entry.py       — Coordinate input widget.

Design note:
  This package contains the ONLY code that should import DirectGui,
  OnscreenText, or TextNode. If a widget construction or setText call
  shows up outside ui/, that's a leak — move it here and expose a
  tick()/set_state() method that the composition root calls.
"""
