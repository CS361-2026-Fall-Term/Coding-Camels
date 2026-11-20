"""The world: terrain and person."""
from world.terrain import Terrain
from world.person import MissingPerson
from world.map_selection import build_tile_obj


class World:
    """Aggregates the static terrain and missing person."""

    def __init__(self, render, loader, map_selection=None):
        self.render = render
        self.loader = loader
        tile_model = build_tile_obj(map_selection, "land") if map_selection is not None else "assets/10kmTerrain.obj"
        road_model = build_tile_obj(map_selection, "road") if map_selection is not None else None
        building_model = build_tile_obj(map_selection, "building") if map_selection is not None else None
        self.terrain = Terrain(
            render, loader, model_path=tile_model, map_selection=map_selection,
            road_model_path=road_model, building_model_path=building_model,
        )
        self.map_selection = map_selection

    def initialize_person(self, person_xy, sample_position=None):
        """Reposition the person in the world."""
        person_radius = MissingPerson.horizontal_spawn_radius(self.loader)
        if sample_position is None:
            sample_position = lambda: person_xy
        person_xy = self.terrain.resolve_person_spawn(
            person_xy, person_radius, sample_position,
        )
        self.person = MissingPerson(
            self.render, self.loader, self.terrain.get_z ,
            person_xy[0], person_xy[1],
        )
