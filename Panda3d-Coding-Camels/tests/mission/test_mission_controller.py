import unittest
from unittest.mock import MagicMock
from mission.mission_controller import MissionController, MissionState
from app.events import EventBus, PersonDetected, MissionCompleted

class TestMissionController(unittest.TestCase):
    def setUp(self):
        self.bus = EventBus()
        self.app = MagicMock()
        self.app.drone.has_waypoints.return_value = False
        self.app.drone._keys.values.return_value = False
        self.app.probability_map.get_highest_probability_coords.return_value = (0, 0)
        self.app.probability_map.probability_of.return_value = 0.5
        
        self.completed_events = []
        self.bus.subscribe(MissionCompleted, self.completed_events.append)
        
        self.controller = MissionController(self.bus, self.app)

    def test_person_found_success(self):
        self.controller.state = MissionState.SEARCHING
        self.bus.emit(PersonDetected(position=None, distance=10, confidence=1.0))
        
        self.assertEqual(self.controller.state, MissionState.COMPLETED)
        self.assertEqual(len(self.completed_events), 1)
        self.assertEqual(self.completed_events[0].outcome, "found")

    def test_timeout_failure(self):
        self.controller.state = MissionState.SEARCHING
        self.controller.time_budget = 10.0
        
        self.controller.tick(11.0)  # Tick past the budget
        
        self.assertEqual(self.controller.state, MissionState.COMPLETED)
        self.assertEqual(len(self.completed_events), 1)
        self.assertEqual(self.completed_events[0].outcome, "timeout")

if __name__ == "__main__":
    unittest.main()
