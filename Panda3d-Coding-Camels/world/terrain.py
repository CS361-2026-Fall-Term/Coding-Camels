"""Terrain loading, world-space z queries, and ground clamping."""
from panda3d.core import (
    Vec3, Vec4, Point3, Material,
    CollisionNode, CollisionRay, CollisionTraverser, CollisionHandlerQueue,
    BitMask32,
)
from world.ground_collision import GroundHeightIndex
from world.environment import EnvironmentGenerator


ELEVATION_OFFSET = 0.0
ENV_DENSITY = 1000  #??? should this calculate based on CONFIG_TERRAIN_SCALE?
from app.config import TERRAIN_SCALE as CONFIG_TERRAIN_SCALE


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
        self._setup_env_objects(self.model.getTightBounds(self.render), loader)

        # Cached for clamp_drone: skip max_height until the drone moves.
        self._cached_xy = None
        self._cached_height = None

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
    # SETUP
    # ------------------------------------------------------------------

    def _load_and_style(self, loader):
        self.model = loader.loadModel("assets/1kmTerrain.obj")
        self.model.setTwoSided(True)

        # Find individual sub-nodes for Terrain, Roads, and Buildings
        self.terrain_node = self.model.find("**/Terrain.003")
        self.roads_node = self.model.find("**/Roads.003")
        self.buildings_node = self.model.find("**/Buildings.003")

        # Enable collision masks on sub-nodes first
        if not self.terrain_node.isEmpty():
            self.terrain_node.set_collide_mask(CollisionNode.get_default_collide_mask())
            mat = Material()
            mat.setAmbient(Vec4(0.12, 0.28, 0.10, 1))
            mat.setDiffuse(Vec4(0.12, 0.28, 0.10, 1))
            mat.setSpecular(Vec4(0, 0, 0, 1))
            mat.setShininess(0)
            self.terrain_node.setMaterial(mat, 1)

        if not self.roads_node.isEmpty():
            self.roads_node.set_collide_mask(CollisionNode.get_default_collide_mask())
        if not self.buildings_node.isEmpty():
            self.buildings_node.set_collide_mask(CollisionNode.get_default_collide_mask())

        # Transform the model FIRST so parent transforms (rotation, position, scale) apply to sub-nodes
        self.model.reparentTo(self.render)
        self.model.setPos(0, 0, ELEVATION_OFFSET)
        self.model.setHpr(0, 90, 0)
        self.model.setScale(CONFIG_TERRAIN_SCALE)

        # NOW build GroundHeightIndexes AFTER the model is fully transformed into world space
        self.terrain_index = GroundHeightIndex.from_model(self.terrain_node, self.render) if not self.terrain_node.isEmpty() else None
        self.roads_index = GroundHeightIndex.from_model(self.roads_node, self.render) if not self.roads_node.isEmpty() else None
        self.buildings_index = GroundHeightIndex.from_model(self.buildings_node, self.render) if not self.buildings_node.isEmpty() else None

        self.node = self.terrain_node if not self.terrain_node.isEmpty() else self.model
        self.ground_index = GroundHeightIndex.from_model(self.model, self.render)

        lo, hi = self.model.getTightBounds(self.render)
        self._bounds_min = lo
        self._bounds_max = hi

    def get_surface_info(self, x, y):
        """Returns (z_height, surface_type) at (x, y) using pure spatial indexes (no raycast hanging)."""
        margin = 0.1  # Tight margin so roads are only detected directly underneath
        
        # 1. Check Roads FIRST (since they are thin/sparse lines)
        if self.roads_index and self.roads_index.max_height(x - margin, y - margin, x + margin, y + margin) is not None:
            z = self.roads_index.max_height(x - margin, y - margin, x + margin, y + margin)
            return z, "Roads"
            
        # 2. Check Buildings SECOND
        if self.buildings_index and self.buildings_index.max_height(x - margin, y - margin, x + margin, y + margin) is not None:
            z = self.buildings_index.max_height(x - margin, y - margin, x + margin, y + margin)
            return z, "Buildings"
            
        # 3. Default to Terrain height via GroundHeightIndex
        if self.terrain_index:
            z = self.terrain_index.max_height(x - margin, y - margin, x + margin, y + margin)
            if z is not None:
                return z, "Terrain"
                
        # Fallback to general ground index if terrain_index margin misses
        z_general = self.ground_index.max_height(x - 0.5, y - 0.5, x + 0.5, y + 0.5)
        if z_general is not None:
            return z_general, "Terrain"
                
        return 0.0, "Terrain"
        # ------------------------------------------------------------------
    # Z QUERY
    # ------------------------------------------------------------------

    def get_z(self, x, y):
        """World-space z of the terrain at (x, y). Returns 0.0 if the ray misses."""
        z, _ = self.get_surface_info(x, y)
        return z

    def snapped_waypoint(self, x, y, clearance):
        """Return (x, y, terrain_z + clearance)."""
        return (x, y, self.get_z(x, y) + clearance)

    # ------------------------------------------------------------------
    # DRONE HEIGHT CLAMP
    # ------------------------------------------------------------------

    def clamp_drone(self, drone, bottom_offset, footprint_radius, min_agl=0.05):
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
            minimum_z = self._cached_height - bottom_offset + min_agl
            if position.z < minimum_z:
                drone.node.setZ(self.render, minimum_z)

    # ------------------------------------------------------------------
    # ENVIRONMENT GENERATION
    # ------------------------------------------------------------------
    def _setup_env_objects(self, terrain_bounds, loader):
        self.environment_generator = EnvironmentGenerator(
            render=self.render,
            loader=loader,
            get_ground_height=self.get_surface_info,
            terrain_bounds=terrain_bounds,
            chunk_size=100
        )

        self.environment_generator.generate(number_of_objects=ENV_DENSITY)
        print("Generation complete!     :)")