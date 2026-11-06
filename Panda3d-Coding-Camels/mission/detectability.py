"""Detectability model — KR-05. Confidence that a person detection is real."""

"""Andrew note: This might not be necessary for our implementation"""


class DetectabilityModel:
    """Decides whether a `person` Detection is real or noise.

    TODO: model with team. Candidates:
        - naive: first detection counts
        - cumulative: N hits within a radius
        - probabilistic: detection probability × spatial likelihood
    """

    def __init__(self, confidence_threshold: float = 0.7):
        self.threshold = confidence_threshold

    def observe(self, detection) -> float:
        raise NotImplementedError

    def is_confirmed(self, detection) -> bool:
        raise NotImplementedError
