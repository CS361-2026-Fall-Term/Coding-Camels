"""Scenario configuration — the input to a mission (KR-02)."""
from dataclasses import dataclass, field
from panda3d.core import Point3


@dataclass
class ScenarioConfig:
    """All the parameters a mission needs at start.

    TODO: decide the final field set with the team. Current sketch:
        - person_position: where the missing person actually is
        - last_known_position: LKP seed for the probability map
        - lkp_uncertainty_radius: how spread the initial probability is
        - time_budget_seconds: when to auto-abort
        - detection_threshold: confidence needed to declare "found"
    """
    name: str = "default"
    person_position: Point3 = field(default_factory=lambda: Point3(0, 0, 0))
    last_known_position: Point3 = field(default_factory=lambda: Point3(0, 0, 0))
    lkp_uncertainty_radius: float = 100.0
    time_budget_seconds: float = 300.0
    detection_threshold: float = 0.7
