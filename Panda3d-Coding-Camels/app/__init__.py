"""Composition root and application-level infrastructure.

This package has two roles that are intentionally separated:

  1. Infrastructure (importable from any layer):
       config.py  - Application-wide constants. Imports nothing from the codebase.
       events.py  - EventBus and event dataclasses. Imports nothing from the codebase.

  2. Composition root (imported only by main.py):
       app.py     - The App(ShowBase) class. Constructs every subsystem, wires
                    them together, and runs the per-frame update loop.

Import rules:
  - config.py and events.py may be imported by ANY layer (world, sensing,
    flight, mission, ui). They are the bottom of the dependency graph.
  - app.py may import from every other layer — it is the only file allowed
    to cross layer boundaries. Nothing may import app.py except main.py.
  - When adding a new subsystem, construct it in app.py::_setup_* and pass
    it explicitly to the object that needs it. Do not let lower layers
    reach up to App.
"""
