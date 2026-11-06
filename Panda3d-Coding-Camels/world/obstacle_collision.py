"""Swept point versus expanded boxes, independent of the renderer."""


def safe_fraction(start, end, boxes):
    """Return how far a movement can travel before entering any box.

    Boxes already include the drone's size and a small clearance. Testing
    the entire segment prevents tunnelling when a frame moves past a box.
    """
    fraction = 1.0
    for lower, upper in boxes:
        enter, leave = 0.0, 1.0
        for axis in range(3):
            delta = end[axis] - start[axis]
            if abs(delta) < 1e-12:
                if start[axis] <= lower[axis] or start[axis] >= upper[axis]:
                    break
                continue
            near = (lower[axis] - start[axis]) / delta
            far = (upper[axis] - start[axis]) / delta
            if near > far:
                near, far = far, near
            enter, leave = max(enter, near), min(leave, far)
            if enter >= leave:
                break
        else:
            if enter < leave and leave > 0:
                fraction = min(fraction, max(0.0, enter - 1e-6))
    return fraction
