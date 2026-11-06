"""Human guidance processor — KR-09, KR-10."""
from app.events import EventBus, GuidanceReceived


class GuidanceProcessor:
    """Applies operator guidance to mission state, emits acknowledgment.

    TODO: design with team. Will subscribe to GuidanceReceived and emit
    GuidanceApplied when the input has been folded into the probability map.
    """

    def __init__(self, events: EventBus):
        self.events = events

    def on_guidance(self, event: GuidanceReceived) -> None:
        raise NotImplementedError
