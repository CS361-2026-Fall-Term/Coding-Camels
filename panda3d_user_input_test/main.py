#!/usr/bin/env python

# Author: tobspr
#
# Last Updated: 2016-04-30
#
# This tutorial provides an example of using the ShaderTerrainMesh class

from direct.showbase.ShowBase import ShowBase
from panda3d.core import ShaderTerrainMesh, Shader, load_prc_file_data
from panda3d.core import SamplerState
from panda3d.core import Vec3
from panda3d.core import TextNode
from direct.gui.OnscreenText import OnscreenText
from direct.gui.DirectGui import DirectEntry
import math


def addInstructions(pos, msg):
    return OnscreenText(text=msg, style=1, fg=(1, 1, 1, 1), scale=.05,
                        shadow=(0, 0, 0, 1), parent=base.a2dTopLeft,
                        pos=(0.08, -pos - 0.04), align=TextNode.ALeft)

class Drone:

    # General parameters
    SCALE = 5.0
    ALTITUDE_SPEED = 50.0
    MIN_ALTITUDE = -50.0
    MAX_ALTITUDE = 500.0
    INIT_ALTITUDE = 100.0

    # Circle parameters
    RADIUS = 150.0
    ANGULAR_SPEED = 30.0   # deg/sec

    def __init__(self, parent, position=Vec3(0, 0, INIT_ALTITUDE)):
        self.node = base.loader.load_model("models/misc/sphere")
        self.node.reparent_to(parent)
        self.node.set_scale(self.SCALE)
        self.node.set_color(1.0, 0.0, 0.0, 1.0)

        self.center = Vec3(position.x, position.y, 0.0)
        self.altitude = position.z
        self.node.set_pos(Vec3(self.center.x + self.RADIUS,
                               self.center.y,
                               self.altitude))

        self._keys = {"up": False, "down": False}
        self._angle = 0.0   # degrees along the circle

    def bind_keys(self, acceptor):
        acceptor.accept("arrow_up",      self._set_key, ["up", True])
        acceptor.accept("arrow_up-up",   self._set_key, ["up", False])
        acceptor.accept("arrow_down",    self._set_key, ["down", True])
        acceptor.accept("arrow_down-up", self._set_key, ["down", False])

    def _set_key(self, key, value):
        self._keys[key] = value

    def update(self, dt):
        self._angle = (self._angle + self.ANGULAR_SPEED * dt) % 360.0

        if self._keys["up"]:
            self.altitude += self.ALTITUDE_SPEED * dt
        if self._keys["down"]:
            self.altitude -= self.ALTITUDE_SPEED * dt
        self.altitude = max(self.MIN_ALTITUDE, min(self.MAX_ALTITUDE, self.altitude))

        # Polar to Cartesian coords
        rad = math.radians(self._angle)
        x = self.center.x + math.cos(rad) * self.RADIUS
        y = self.center.y + math.sin(rad) * self.RADIUS
        self.node.set_pos(Vec3(x, y, self.altitude))

    @property
    def position(self):
        return self.node.get_pos()

    @property
    def vertical_state(self):
        """One of: 'Ascending', 'Descending', 'Hovering'."""
        if self._keys["up"] and not self._keys["down"]:
            return "Status: Ascending"
        if self._keys["down"] and not self._keys["up"]:
            return "Status: Descending"
        return "Status: Maintaining Altitude"


class DroneLabel:
    """A text label that floats next to a node and faces the camera."""

    OFFSET = Vec3(0, 0, 15)   # how far above the drone to sit

    def __init__(self, parent, target):
        self.target = target                       # a NodePath
        self.node = TextNode("drone-label")
        self.node.setText("")
        self.node.setAlign(TextNode.ACenter)
        self.node.setTextColor(1, 1, 1, 1)

        self.np = parent.attach_new_node(self.node)
        self.np.setScale(8)                        # tune to taste
        self.np.setBillboardPointEye()             # always face the camera
        self.np.setLightOff()
        self.np.setBin("fixed", 100)               # draw on top of the sphere
        self.np.setDepthTest(False)

    def update(self):
        self.np.set_pos(self.target.get_pos() + self.OFFSET)
        p = self.target.get_pos()
        self.node.setText(f"({p.x:.0f}, {p.y:.0f}, {p.z:.0f})")


class ShaderTerrainDemo(ShowBase):
    def __init__(self):

        # Load some configuration variables, its important for this to happen
        # before the ShowBase is initialized
        load_prc_file_data("", """
            textures-power-2 none
            gl-coordinate-system default
            window-title Panda3D ShaderTerrainMesh Demo
            filled-wireframe-apply-shader true

            # As an optimization, set this to the maximum number of cameras
            # or lights that will be rendering the terrain at any given time.
            stm-max-views 8

            # Further optimize the performance by reducing this to the max
            # number of chunks that will be visible at any given time.
            stm-max-chunk-count 2048
        """)

        # Initialize the showbase
        ShowBase.__init__(self)

        # Increase camera FOV as well as the far plane
        self.camLens.set_fov(90)
        self.camLens.set_near_far(0.1, 50000)

        # Set camera position
        self.disableMouse()
        self.camera.set_pos(128, -128, 0)

        # Construct the terrain
        self.terrain_node = ShaderTerrainMesh()

        # Set a heightfield, the heightfield should be a 16-bit png and
        # have a quadratic size of a power of two.
        heightfield = self.loader.loadTexture("heightfield.png")
        heightfield.wrap_u = SamplerState.WM_clamp
        heightfield.wrap_v = SamplerState.WM_clamp
        self.terrain_node.heightfield = heightfield

        # Set the target triangle width. For a value of 10.0 for example,
        # the terrain will attempt to make every triangle 10 pixels wide on screen.
        self.terrain_node.target_triangle_width = 10.0

        # Generate the terrain
        self.terrain_node.generate()


        # Attach the terrain to the main scene and set its scale. With no scale
        # set, the terrain ranges from (0, 0, 0) to (1, 1, 1)
        self.terrain = self.render.attach_new_node(self.terrain_node)
        self.terrain.set_scale(1024, 1024, 100)
        self.terrain.set_pos(-512, -512, -70.0)

        # Set a shader on the terrain. The ShaderTerrainMesh only works with
        # an applied shader. You can use the shaders used here in your own application
        terrain_shader = Shader.load(Shader.SL_GLSL, "terrain.vert.glsl", "terrain.frag.glsl")
        self.terrain.set_shader(terrain_shader)
        self.terrain.set_shader_input("camera", self.camera)

        # Shortcut to view the wireframe mesh
        self.accept("f3", self.toggleWireframe)

        # Set some texture on the terrain
        grass_tex = self.loader.loadTexture("textures/grass.png")
        grass_tex.set_minfilter(SamplerState.FT_linear_mipmap_linear)
        grass_tex.set_anisotropic_degree(16)
        self.terrain.set_texture(grass_tex)

        # Load a skybox - you can safely ignore this code
        skybox = self.loader.loadModel("models/skybox.bam")
        skybox.reparent_to(self.render)
        skybox.set_scale(20000)

        skybox_texture = self.loader.loadTexture("textures/skybox.jpg")
        skybox_texture.set_minfilter(SamplerState.FT_linear)
        skybox_texture.set_magfilter(SamplerState.FT_linear)
        skybox_texture.set_wrap_u(SamplerState.WM_repeat)
        skybox_texture.set_wrap_v(SamplerState.WM_mirror)
        skybox_texture.set_anisotropic_degree(16)
        skybox.set_texture(skybox_texture)

        skybox_shader = Shader.load(Shader.SL_GLSL, "skybox.vert.glsl", "skybox.frag.glsl")
        skybox.set_shader(skybox_shader)
        
        # Add instructions
        self.inst1 = addInstructions(0.06, "[Up Arrow]: Raise Altitude")
        self.inst2 = addInstructions(0.12, "[Down Arrow]: Lower Altitude")

        # Add status label
        self.status_label = OnscreenText(
            text="",
            style=1, fg=(1, 1, 1, 1), scale=0.05,
            shadow=(0, 0, 0, 1), parent=base.a2dTopLeft,
            pos=(0.08, -0.24), align=TextNode.ALeft,
        )

        # Drone setup
        self.drone = Drone(self.render)
        self.drone.bind_keys(self) 
        self.drone_label = DroneLabel(self.render, self.drone.node)

        self.taskMgr.add(self.update, "update")

        entry = DirectEntry(
            scale=0.07, initialText="300", numLines=1,
            command=self.apply_radius,
            suppressKeys=True,
        )
        entry.setPos(-0.4, 0, -0.7)

    def apply_radius(self, text):
        try:
            radius = float(text)
        except ValueError:
            print(f"'{text}' is not a valid number")
            return
        if radius <= 0:
            print("Radius must be positive")
            return
        self.drone.RADIUS = radius

    def update_camera(self):
        self.camera.lookAt(self.drone.node)

    def update(self, task):
        dt = globalClock.getDt()
        self.drone.update(dt)
        self.drone_label.update()
        self.status_label.setText(self.drone.vertical_state)

        self.update_camera()

        return task.cont

ShaderTerrainDemo().run()
