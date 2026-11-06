"""Shared movement primitive: rotate toward a target, then translate."""
from panda3d.core import Point3


def move_toward(drone, target, speed, dt):
    """Rotate toward `target`, then translate up to `speed * dt`.

    Returns True when the drone is within 0.1 units of the target (arrived).
    Returns False otherwise (still rotating or still traveling).

    The drone does not translate until its heading is aligned — see
    Drone.face_point for the alignment gate. This is what keeps waypoint
    following visually clean (drone turns, then flies, never crabwalks).
    """
    current_pos = Point3(drone.node.getPos())
    target = Point3(target)

    if not drone.face_point(target, dt):
        return False

    direction = target - current_pos
    distance = direction.length()
    if distance < 0.1:
        drone.node.setPos(target)
        return True

    direction.normalize()
    movement = speed * dt
    if movement >= distance:
        drone.node.setPos(target)
        return True

    drone.node.setPos(current_pos + direction * movement)
    return False
