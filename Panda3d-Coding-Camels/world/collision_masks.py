from panda3d.core import (BitMask32, CollisionBox, CollisionNode)

# LIDAR uses its own collision bit so it does not interfere with the
# existing terrain-height collision ray in main.py.
LIDAR_COLLISION_MASK = BitMask32.bit(21)


def add_lidar_collision_box(node):
    """
    Attach a bounding-box collision solid to a tagged scene object.

    The collision solid lets a CollisionSegment detect the object. The
    original model remains responsible for its visual appearance.
    """
    object_type = node.getNetTag("object_type")
    if object_type == "":
        return None

    if node.hasPythonTag("lidar_collision_node"):
        return node.getPythonTag("lidar_collision_node")

    result = node.getTightBounds(node)
    if result is None:
        print(f"LIDAR: Could not create collision bounds for {node.getName()}.")
        return None

    object_min, object_max = result
    center = (object_min + object_max) / 2
    half_x = max((object_max.x - object_min.x) / 2, 0.001)
    half_y = max((object_max.y - object_min.y) / 2, 0.001)
    half_z = max((object_max.z - object_min.z) / 2, 0.001)

    return add_lidar_collision_shapes(
        node,
        (CollisionBox(center, half_x, half_y, half_z),),
    )


def add_lidar_collision_shapes(node, solids):
    """Attach custom collision solids to a tagged scene object for LIDAR."""
    object_type = node.getNetTag("object_type")
    if object_type == "":
        return None

    if node.hasPythonTag("lidar_collision_node"):
        return node.getPythonTag("lidar_collision_node")

    solids = tuple(solids)
    if not solids:
        raise ValueError("At least one LIDAR collision solid is required.")

    collision_node = CollisionNode(f"{node.getName()}_lidar_collision")
    collision_node.setFromCollideMask(BitMask32.allOff())
    collision_node.setIntoCollideMask(LIDAR_COLLISION_MASK)
    for solid in solids:
        collision_node.addSolid(solid)

    collision_node_path = node.attachNewNode(collision_node)
    collision_node_path.setPythonTag("lidar_object", node)
    node.setPythonTag("lidar_collision_node", collision_node_path)

    return collision_node_path


def add_lidar_collision_mask(node):
    """Let LIDAR segments hit this node without changing its other masks."""
    node.setCollideMask(node.getCollideMask() | LIDAR_COLLISION_MASK)
