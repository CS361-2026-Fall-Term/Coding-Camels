"""Developer-facing visualizations.

Not operator-facing — this package renders debug wireframes for
inspecting the simulation from outside: collision box outlines,
detection frustum, ray paths, endpoint markers. Toggled as a group;
no game logic depends on this.

Import rules:
  - MAY import: sensing/, flight/, world/, app.config, app.events
  - MAY NOT import: mission/, ui/, app.app
  - IMPORTED BY: app.app only

Design note:
  Debug code is not shipped to end users. Everything here is behind
  a toggle (default OFF). The package is a peer of ui/ — both are
  leaves that read from the simulation; only ui/ is user-visible.
"""
