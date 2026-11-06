"""Waypoint route following: owns the route and advances the drone through it."""
from panda3d.core import Point3
from flight.movement import move_toward


class NavigationController:
    """Owns the current route and advances the drone along it.

    State:
        route         — list of Point3 waypoints
        route_index   — index of the *current* target in `route`
        route_active  — whether the drone is following a route at all
    """

    def __init__(self, drone, speed):
        self.drone = drone
        self.speed = speed
        self.route = []
        self.route_index = 1
        self.route_active = False

    def set_route(self, waypoints):
        """Set a new route. First waypoint is current drone position.

        Waypoints may be tuples, lists, or Point3. Duplicates of the drone's
        current position are the only thing filtered (kept as index 0).
        """
        self.route = [Point3(self.drone.node.getPos())]
        for wp in waypoints:
            if isinstance(wp, (list, tuple)):
                self.route.append(Point3(wp[0], wp[1], wp[2]))
            else:
                self.route.append(Point3(wp))
        self.route_index = 1
        self.route_active = True
        print("LIDAR: Search trajectory received.")

    def clear_route(self):
        self.route = []
        self.route_index = 1
        self.route_active = False

    def update_route(self, dt):
        """Move along the route toward the current waypoint.

        Advances `route_index` on arrival. Returns True the frame that the
        route completes (route_index past the end), False otherwise.
        """
        if self.route_index >= len(self.route):
            self.route_active = False
            return True
        target = self.route[self.route_index]
        reached = move_toward(self.drone, target, self.speed, dt)
        if reached:
            self.route_index += 1
        return False
