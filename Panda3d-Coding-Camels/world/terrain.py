"""Terrain loading, world-space z queries, and ground clamping."""
from panda3d.core import (
    Vec3, Vec4, Point3, Material,
    CollisionNode, CollisionRay, CollisionTraverser, CollisionHandlerQueue,
    BitMask32, Filename, NodePath, CollisionBox,
)
from world.ground_collision import GroundHeightIndex
from world.map_selection import MAP_SIZE_M, SPLIT_OBJECT_HORIZONTAL_FACTOR
from world.collision_masks import LIDAR_COLLISION_MASK


ELEVATION_OFFSET = 0.0
from app.config import TERRAIN_SCALE as CONFIG_TERRAIN_SCALE
SPLIT_OBJECT_VERTICAL_OFFSET = -92.3 * CONFIG_TERRAIN_SCALE


def _iter_model_triangles(model, render):
    from panda3d.core import GeomVertexReader

    paths = list(model.findAllMatches("**/+GeomNode"))
    if model.node().isGeomNode() and model not in paths:
        paths.append(model)
    for path in paths:
        transform = path.getMat(render)
        for geom_index in range(path.node().getNumGeoms()):
            geom = path.node().getGeom(geom_index)
            reader = GeomVertexReader(geom.getVertexData(), "vertex")
            vertices = []
            while not reader.isAtEnd():
                vertices.append(transform.xformPoint(reader.getData3()))
            for primitive_index in range(geom.getNumPrimitives()):
                primitive = geom.getPrimitive(primitive_index).decompose()
                for index in range(primitive.getNumPrimitives()):
                    start = primitive.getPrimitiveStart(index)
                    end = primitive.getPrimitiveEnd(index)
                    if end - start == 3:
                        yield tuple(
                            vertices[primitive.getVertex(i)]
                            for i in range(start, end)
                        )


def _connected_component_bounds(triangles):
    triangles = list(triangles)
    parents = list(range(len(triangles)))

    def find(index):
        while parents[index] != index:
            parents[index] = parents[parents[index]]
            index = parents[index]
        return index

    vertex_owner = {}
    for triangle_index, points in enumerate(triangles):
        for point in points:
            key = tuple(round(value, 3) for value in point)
            owner = vertex_owner.setdefault(key, triangle_index)
            root_a, root_b = find(triangle_index), find(owner)
            if root_a != root_b:
                parents[root_b] = root_a

    components = {}
    for triangle_index, points in enumerate(triangles):
        components.setdefault(find(triangle_index), []).extend(points)

    return [
        (
            Point3(*(min(point[axis] for point in points) for axis in range(3))),
            Point3(*(max(point[axis] for point in points) for axis in range(3))),
        )
        for points in components.values()
    ]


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

    def __init__(self, render, loader, model_path="assets/10kmTerrain.obj",
                 map_selection=None, road_model_path=None, building_model_path=None):
        self.render = render
        self._load_and_style(loader, model_path, map_selection,
                             road_model_path, building_model_path)
        self._setup_ray()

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

    def _load_and_style(self, loader, model_path, map_selection,
                        road_model_path, building_model_path):
        # Panda's VFS treats a raw Windows drive path as a relative model
        # name; convert native OS paths before passing cached OBJ crops in.
        model_filename = Filename.fromOsSpecific(str(model_path))
        self.model = loader.loadModel(model_filename)
        self.model.setTwoSided(True)

        # Map-selection loads land, roads, and buildings from their separate
        # exports; retain the legacy combined OBJ path when no tile is given.
        self.roads_model = self._load_optional_model(loader, road_model_path)
        self.buildings_model = self._load_optional_model(loader, building_model_path)
        self.terrain_node = self._find_node(self.model, ("Terrain.001", "Terrain.003"))
        self.roads_node = (self._find_node(self.roads_model, ("Roads.002", "Roads.001", "Roads.003"))
                           if self.roads_model else self._find_node(self.model, ("Roads.003", "Roads.001")))
        self.buildings_node = (self._find_node(self.buildings_model, ("Buildings.002", "Buildings.001", "Buildings.003"))
                               if self.buildings_model else self._find_node(self.model, ("Buildings.003", "Buildings.001")))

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

        # Transform land in its source frame (1/8 export scale).
        self.model.reparentTo(self.render)
        self.model.setPos(0, 0, ELEVATION_OFFSET)
        self.model.setHpr(0, 90, 0)
        self.model.setScale(CONFIG_TERRAIN_SCALE)

        # Center the chosen projected tile at the origin so existing drone,
        # waypoint, and obstacle code operates in a tile-local world frame.
        if map_selection is not None:
            x0, y0, x1, y1 = map_selection.bounds
            # Use the full source map's fixed origin. OBJ loaders retain
            # unused source vertices in bounds, so cropped mesh bounds are
            # not a reliable tile origin.
            center_x = -MAP_SIZE_M / 2.0 + (x0 + x1) / 2.0
            center_y = -MAP_SIZE_M / 2.0 + (y0 + y1) / 2.0
            self.model.setX(self.render, self.model.getX(self.render) - center_x)
            self.model.setY(self.render, self.model.getY(self.render) - center_y)

            # Split road/building exports use coordinates 10x larger than the
            # land OBJ and a vertical datum 92.3 units lower. Normalize them
            # into the same Panda world frame without indexing them as ground.
            for layer_model, layer_name in ((self.roads_model, "road"),
                                            (self.buildings_model, "building")):
                if layer_model is None:
                    continue
                layer_model.reparentTo(self.render)
                layer_model.setHpr(0, 90, 0)
                layer_model.setScale(
                    CONFIG_TERRAIN_SCALE / SPLIT_OBJECT_HORIZONTAL_FACTOR[layer_name]
                )
                layer_model.setPos(self.render, -center_x, -center_y,
                                   SPLIT_OBJECT_VERTICAL_OFFSET)
                layer_model.setTwoSided(True)
            if self.roads_model is not None:
                self.roads_model.setTag("object_type", "road")
                if not self.roads_node.isEmpty():
                    self.roads_node.setTag("object_type", "road")
            if self.buildings_model is not None:
                self.buildings_model.setTag("object_type", "building")
                if not self.buildings_node.isEmpty():
                    self.buildings_node.setTag("object_type", "building")

        # NOW build GroundHeightIndexes AFTER the model is fully transformed into world space
        self.terrain_index = self._build_height_index(self.terrain_node, required=True)
        self.roads_index = self._build_height_index(self.roads_node)
        self.buildings_index = self._build_height_index(self.buildings_node)
        self.building_lidar_proxies = self._make_building_lidar_proxies()

        self.node = self.terrain_node if not self.terrain_node.isEmpty() else self.model
        # Only the land mesh participates in automatic floor following/clamp.
        self.ground_index = self.terrain_index

        lo, hi = self.model.getTightBounds(self.render)
        if map_selection is not None:
            width = x1 - x0
            height = y1 - y0
            self._bounds_min = Point3(-width / 2.0, -height / 2.0, lo.z)
            self._bounds_max = Point3(width / 2.0, height / 2.0, hi.z)
            return
        self._bounds_min = lo
        self._bounds_max = hi

    @staticmethod
    def _load_optional_model(loader, model_path):
        if model_path is None:
            return None
        return loader.loadModel(Filename.fromOsSpecific(str(model_path)))

    @staticmethod
    def _find_node(model, names):
        for name in names:
            node = model.find(f"**/{name}")
            if not node.isEmpty():
                return node
        return NodePath()

    def _build_height_index(self, node, required=False):
        """Build a surface index, allowing a tile to omit roads/buildings."""
        if node.isEmpty():
            if required:
                raise ValueError("Selected terrain tile has no terrain mesh")
            return None
        try:
            return GroundHeightIndex.from_model(node, self.render)
        except ValueError:
            if required:
                raise
            return None

    def _make_building_lidar_proxies(self):
        """Create one tagged LIDAR box per connected building component.

        Component-sized proxies keep the planner from treating all buildings
        in a tile as one enormous obstacle. Use every mesh triangle here:
        GroundHeightIndex intentionally discards vertical wall faces.
        """
        proxies = []
        triangles = _iter_model_triangles(self.buildings_node, self.render)
        for number, (minimum, maximum) in enumerate(
            _connected_component_bounds(triangles), start=1
        ):
            center = (minimum + maximum) * 0.5
            half = (maximum - minimum) * 0.5
            proxy = self.render.attachNewNode(f"building_lidar_{number}")
            proxy.setPos(self.render, center)
            proxy.setTag("object_type", "building")
            proxy.setPythonTag("lidar_bounds", (Point3(minimum), Point3(maximum)))

            collider = CollisionNode(f"building_lidar_box_{number}")
            collider.setFromCollideMask(BitMask32.allOff())
            collider.setIntoCollideMask(LIDAR_COLLISION_MASK)
            collider.addSolid(CollisionBox(
                Point3(0, 0, 0), max(half.x, 0.1), max(half.y, 0.1), max(half.z, 0.1),
            ))
            collider_path = proxy.attachNewNode(collider)
            collider_path.setPythonTag("lidar_object", proxy)
            proxies.append(proxy)
        return proxies

    def get_surface_info(self, x, y):
        """Returns (z_height, surface_type) at (x, y) using pure spatial indexes (no raycast hanging)."""
        margin = 0.1  # Tight margin so roads are only detected directly underneath
        
        road_present = bool(self.roads_index and self.roads_index.max_height(
            x - margin, y - margin, x + margin, y + margin) is not None)
        building_present = bool(self.buildings_index and self.buildings_index.max_height(
            x - margin, y - margin, x + margin, y + margin) is not None)

        # Roads/buildings can classify the surface but never set floor height.
        if self.terrain_index:
            z = self.terrain_index.max_height(x - margin, y - margin, x + margin, y + margin)
            if z is not None:
                return z, "Roads" if road_present else "Buildings" if building_present else "Terrain"
                
        # Fallback to general ground index if terrain_index margin misses
        # OBJ exports can leave tiny holes or place the last boundary vertex
        # just outside the tile. Search progressively nearby ground instead
        # of returning z=0, which would lift grid corners far above the mesh.
        for radius in (2.0, 8.0, 25.0):
            z_general = self.ground_index.max_height(
                x - radius, y - radius, x + radius, y + radius,
            )
            if z_general is not None:
                surface = "Roads" if road_present else "Buildings" if building_present else "Terrain"
                return z_general, surface
                
        return 0.0, "Terrain"
        # ------------------------------------------------------------------
    # Z QUERY
    # ------------------------------------------------------------------

    def get_z(self, x, y):
        """World-space z of the terrain at (x, y). Returns 0.0 if the ray misses."""
        z, _ = self.get_surface_info(x, y)
        return z

    def snapped_waypoint(self, x, y, clearance, footprint_radius=0.0):
        """Return a waypoint above the highest ground under the drone footprint."""
        radius = max(0.0, footprint_radius)
        ground_z = self.ground_index.max_height(
            x - radius, y - radius, x + radius, y + radius,
        )
        if ground_z is None:
            ground_z = self.get_z(x, y)
        return (x, y, ground_z + clearance)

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
