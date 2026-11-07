"""Terrain loading, world-space z queries, and ground clamping."""
from panda3d.core import (
    Vec3, Vec4, Point3, Material,
    CollisionNode, CollisionRay, CollisionTraverser, CollisionHandlerQueue,
    BitMask32,
)
from world.ground_collision import GroundHeightIndex


ELEVATION_OFFSET = -400.0
TERRAIN_SCALE = 5.0


class Terrain:
    """The static ground mesh, plus everything you can ask about it.

    Owns:
      - the model node, its material, and its transform
      - a GroundHeightIndex for fast footprint queries
      - a downward collision ray for single-point z lookups
      - the drone's ground-clamp state

    World coordinates only. Callers pass their own NodePath when asking
    about a specific object (see clamp_drone).
    """

    def __init__(self, render, loader):
        self.render = render
        self._load_and_style(loader)
        self._setup_ray()

        # Cached for clamp_drone: skip max_height until the drone moves.
        self._cached_xy = None
        self._cached_height = None

    # ------------------------------------------------------------------
    # SETUP
    # ------------------------------------------------------------------

    def _load_and_style(self, loader):
        self.model = loader.loadModel("assets/1kmTerrain.obj")
        self.model.setTwoSided(True)
        self.model.setTag("object_type", "Buildings.001")

        terrain_node = self.model.find("**/Buildings.001")
        if terrain_node.isEmpty():
            raise RuntimeError("Could not find the terrain node in assets/1kmTerrain.obj")

        mat = Material()
        mat.setAmbient(Vec4(0.12, 0.28, 0.10, 1))
        mat.setDiffuse(Vec4(0.12, 0.28, 0.10, 1))
        mat.setSpecular(Vec4(0, 0, 0, 1))
        mat.setShininess(0)
        terrain_node.setMaterial(mat, 1)

        self.model.reparentTo(self.render)
        self.model.setPos(0, 0, -1 * ELEVATION_OFFSET)
        self.model.setHpr(0, 90, 0)
        self.model.setScale(TERRAIN_SCALE)

        self.node = terrain_node
        self.ground_index = GroundHeightIndex.from_model(terrain_node, self.render)

        # Cache world-space bounds once — the model never moves.
        lo, hi = self.model.getTightBounds(self.render)
        self._bounds_min = lo
        self._bounds_max = hi

    def _setup_ray(self):
        self.node.set_collide_mask(CollisionNode.get_default_collide_mask())
        self._traverser = CollisionTraverser()
        self._queue = CollisionHandlerQueue()
        ray_node = CollisionNode("z_picker_ray")
        ray_node.setIntoCollideMask(BitMask32.allOff())
        self._ray_solid = CollisionRay()
        ray_node.add_solid(self._ray_solid)
        ray_np = self.render.attach_new_node(ray_node)
        self._traverser.add_collider(ray_np, self._queue)

    # ------------------------------------------------------------------
    # Z QUERY
    # ------------------------------------------------------------------

    def get_z(self, x, y):
        """World-space z of the terrain at (x, y). Returns 0.0 if the ray misses."""
        self._ray_solid.set_origin(Point3(x, y, 1000.0))
        self._ray_solid.set_direction(Vec3(0, 0, -1))
        self._traverser.traverse(self.render)
        if self._queue.get_num_entries() > 0:
            self._queue.sort_entries()
            return self._queue.get_entry(0).get_surface_point(self.render).get_z()
        return 0.0

    def snapped_waypoint(self, x, y, clearance):
        """Return (x, y, terrain_z + clearance)."""
        return (x, y, self.get_z(x, y) + clearance)

    # ------------------------------------------------------------------
    # GROUND CLAMP
    # ------------------------------------------------------------------

    def clamp_drone(self, drone, bottom_offset, footprint_radius):
        """Clamp the drone to terrain XY bounds and above-ground Z.

        Called every frame and once after construction. Skips the expensive
        max_height query when the drone hasn't moved since last frame.
        """
        position = drone.node.getPos(self.render)

        clamped_x = max(self._bounds_min.x, min(position.x, self._bounds_max.x))
        clamped_y = max(self._bounds_min.y, min(position.y, self._bounds_max.y))
        if clamped_x != position.x or clamped_y != position.y:
            drone.node.setX(self.render, clamped_x)
            drone.node.setY(self.render, clamped_y)
            position = drone.node.getPos(self.render)

        xy = (position.x, position.y)
        if xy != self._cached_xy:
            self._cached_height = self.ground_index.max_height(
                position.x - footprint_radius, position.y - footprint_radius,
                position.x + footprint_radius, position.y + footprint_radius,
            )
            self._cached_xy = xy

        if self._cached_height is not None:
            minimum_z = self._cached_height - bottom_offset + 0.05
            if position.z < minimum_z:
                drone.node.setZ(self.render, minimum_z)
