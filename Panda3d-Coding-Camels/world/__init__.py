"""The static world: terrain, person, and geometric queries.

This is the leaf layer. It knows about Panda3D and pure geometry helpers,
nothing else. If a lower layer existed, world/ would depend on it — but it
doesn't, so world/ imports only Panda3D.

Responsibilities:
  - Load and style the terrain model.
  - Answer terrain-height queries (single-point and footprint).
  - Own the missing person node.

Import rules:
  - MAY import: panda3d.core, world's own helpers, app.config (constants).
  - MAY NOT import: sensing/, flight/, mission/, ui/, app.app.
  - IMPORTED BY: sensing/, flight/, mission/, ui/, app.app. (Everything above.)

Key files:
  terrain.py       — Terrain model, z-query ray, ground-clamp.
  person.py        — MissingPerson: model + placement + LIDAR tag.
  world.py         — World aggregate: terrain + person.
  collision_masks.py — LIDAR_COLLISION_MASK, PERSON_DETECTOR_MASK, box helpers.
  ground_collision.py — GroundHeightIndex (max-height over footprint).

Design note:
  Anything that exists in the simulation gets its mesh here. Display-only
  visuals (corridor, cone, markers, HUD) live in ui/, not world/. If a
  change requires touching render geometry that no one collides with,
  it doesn't belong in this package.
"""
