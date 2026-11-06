"""Scene lighting. Composition-root helper, not domain logic."""
from panda3d.core import AmbientLight, DirectionalLight


def setup_lights(render):
    """Attach an ambient fill light and a directional key light to render."""
    ambient = AmbientLight("alight")
    ambient.setColor((0.6, 0.6, 0.6, 1))
    render.setLight(render.attachNewNode(ambient))

    directional = DirectionalLight("dlight")
    directional.setColor((0.4, 0.4, 0.4, 1))
    dlnp = render.attachNewNode(directional)
    dlnp.setHpr(0, -60, 0)
    render.setLight(dlnp)
