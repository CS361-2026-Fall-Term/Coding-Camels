# blah blah blah panda3d

from direct.showbase.ShowBase import ShowBase
from panda3d.core import ShaderTerrainMesh, Vec3, Vec4, TextNode, AmbientLight, DirectionalLight, Material
from direct.gui.OnscreenText import OnscreenText
from direct.gui.DirectGui import DirectButton, DirectEntry
from drone import Drone, DroneLabel
from minimap import Minimap
import math



#
# THIS BIT SOLVES A BUG WITH PANDA3D WHERE IT LOADS A BROKEN MODEL FROM ITS INTERNAL CACHE INSTEAD OF THE FOLDER
#
from panda3d.core import loadPrcFileData
# Disable the model cache system entirely
loadPrcFileData("", "model-cache-dir")
loadPrcFileData("", "model-cache-textures #f")



STARTING_POSITION = [0, 30, 10]
DESTINATION_POSITION = [0, 0, 0]
SPEED = 2.0
ELEVATION_OFFSET = 80.0




#Lauren - add new showbase for new window? how to connect to existing showbase?

class main(ShowBase):
    def __init__(self):


        
 
        # Initialize the showbase
        ShowBase.__init__(self)
        alight = AmbientLight('alight')
        alight.setColor((0.6, 0.6, 0.6, 1))
        alnp = self.render.attachNewNode(alight)
        self.render.setLight(alnp)

        # Create a directional light (acts like the sun)
        dlight = DirectionalLight('dlight')
        dlight.setColor((0.4, 0.4, 0.4, 1))
        dlnp = self.render.attachNewNode(dlight)
        dlnp.setHpr(0, -60, 0) # Angle the light down
        self.render.setLight(dlnp)

        self.setBackgroundColor((0.569, 0.847, 1.0, 1))


        self.my_model = self.loader.loadModel("assets/rw.obj")
        self.my_model.setTwoSided(True)
        terrain = self.my_model.find("**/terrain")
        if terrain.isEmpty():
            raise RuntimeError("Could not find the terrain node in assets/rw.obj")
        terrain_material = Material()
        terrain_material.setAmbient(Vec4(0.12, 0.28, 0.10, 1))
        terrain_material.setDiffuse(Vec4(0.12, 0.28, 0.10, 1))
        terrain_material.setSpecular(Vec4(0, 0, 0, 1))
        terrain_material.setShininess(0)
        terrain.setMaterial(terrain_material, 1)
        self.my_model.reparentTo(self.render)
        self.my_model.setPos(0, 0, -1 * ELEVATION_OFFSET)  
        self.my_model.setHpr(0, 90, 0)
        self.my_model.setScale(5.0) 
        self.my_model.reparent_to(self.render)
        # Increase camera FOV as well as the far plane
        self.camLens.set_fov(90)
        self.camLens.set_near_far(0.1, 50000)

        # Set camera position
        self.disableMouse()
        self.camera.set_pos(0, 0, 80)

        # Construct the terrain
        self.terrain_node = ShaderTerrainMesh()


        # Construct Minimap (birds-eye-view of the entire map)
        self.minimap = Minimap(self)   #try to pass groundObj reference to set view angle???
            # !Need to re-write camera movement to only affect drone camera (on z-axis)!
        #name drone camera (differentiates minimap and drone cameras)
        self.droneCamera = self.camera









        # Add instructions
        self.inst1 = OnscreenText(text="[Up Arrow]: Raise Altitude", style=1, fg=(1, 1, 1, 1), scale=.05,
                        shadow=(0, 0, 0, 1), parent=base.a2dTopLeft,
                        pos=(0.08, -0.06 - 0.04), align=TextNode.ALeft)
        self.inst2 = OnscreenText(text="[Down Arrow]: Lower Altitude", style=1, fg=(1, 1, 1, 1), scale=.05,
                        shadow=(0, 0, 0, 1), parent=base.a2dTopLeft,
                        pos=(0.08, -0.12 - 0.04), align=TextNode.ALeft)
        self.inst3 = OnscreenText(text="[Mouse]: Panning and Zooming", style=1, fg=(1, 1, 1, 1), scale=.05,
                        shadow=(0, 0, 0, 1), parent=base.a2dTopLeft,
                        pos=(0.08, -0.18 - 0.04), align=TextNode.ALeft)
        # Add status label
        self.status_label = OnscreenText(
            text="",
            style=1, fg=(1, 1, 1, 1), scale=0.05,
            shadow=(0, 0, 0, 1), parent=base.a2dTopLeft,
            pos=(0.08, -0.28), align=TextNode.ALeft,
        )
        global entry
        entry = DirectEntry(
            scale=0.07, initialText="0,0,0", numLines=1,
            parent=base.a2dTopLeft,
            suppressKeys=True,
        )
        entry.setPos(0.08, -0.12, -0.4)
        self.button = DirectButton(
            text=(
                "Confirm",
            ),
            scale=0.05,
            parent=base.a2dTopLeft,
            pos=(0.9, -0.12, -0.4),
            command=self.confirm_coord
        )
        self.inst2 = OnscreenText(text=f"Destination: {DESTINATION_POSITION}", style=1, fg=(1, 1, 1, 1), scale=.05,
                shadow=(0, 0, 0, 1), parent=base.a2dTopLeft,
                pos=(0.08, -0.44 - 0.04), align=TextNode.ALeft)
    #self.panda_pace.loop()




        # Drone setup
        self.drone = Drone(self.render, STARTING_POSITION)
        self.cam_distance = 20.0     # Distance from drone
        self.cam_heading = 0.0       # Horizontal orbit angle (degrees)
        self.cam_pitch = 20.0        # Vertical orbit angle (degrees)
        self.last_mouse_pos = None
        self.drone.bind_keys(self) 
        self.drone_label = DroneLabel(self.render, self.drone.node)

        self.taskMgr.add(self.update, "update")

    def confirm_coord(self):
        text = entry.get() 
        try:
            coords = [float(x.strip()) for x in text.split(",")]
            if len(coords) != 3:
                print(ValueError("Please enter exactly three coordinates."))
            global DESTINATION_POSITION
            DESTINATION_POSITION = coords
            self.inst2.setText(f"Destination: {DESTINATION_POSITION}")
            print(f"Destination position set to: {DESTINATION_POSITION}")
        except ValueError as e:
            print(f"Invalid input: {e}")































    def update_camera(self, task=None):
        # Check if mouse is within the window bounds
        if self.mouseWatcherNode.hasMouse():
            mpos = self.mouseWatcherNode.getMouse()  # Returns Vec2 (-1 to 1)

            # Check if Left Mouse Button (mouse1) is being held down
            if self.mouseWatcherNode.isButtonDown("mouse1"):
                if self.last_mouse_pos is not None:
                    # Calculate mouse Movement delta since last frame
                    dx = mpos[0] - self.last_mouse_pos[0]
                    dy = mpos[1] - self.last_mouse_pos[1]

                    # Sensitivity multiplier
                    sensitivity = 100.0
                    self.cam_heading += dx * sensitivity
                    self.cam_pitch -= dy * sensitivity

                    # Clamp vertical pitch to prevent camera flipping upside down
                    self.cam_pitch = max(-89.0, min(89.0, self.cam_pitch))

                # Store current position for next frame delta
                self.last_mouse_pos = (mpos.getX(), mpos.getY())
            else:
                # Reset mouse tracker when button is released
                self.last_mouse_pos = None

        # Optional: Scroll wheel zoom (if mouse3 / wheel events are tracked)
        # self.cam_distance = max(5.0, min(100.0, self.cam_distance))

        # Convert Spherical Coordinates (Distance, Heading, Pitch) to Cartesian (X, Y, Z)
        rad_h = math.radians(self.cam_heading)
        rad_p = math.radians(self.cam_pitch)

        # Calculate camera offset vector relative to target
        cam_x = -self.cam_distance * math.cos(rad_p) * math.sin(rad_h)
        cam_y = self.cam_distance * math.cos(rad_p) * math.cos(rad_h)
        cam_z = self.cam_distance * math.sin(rad_p)

        # Target position (drone node)
        target_pos = self.drone.node.getPos()

        # Set new camera position orbiting target
        self.droneCamera.setPos(target_pos + Vec3(cam_y, cam_x, cam_z))

        # Always keep the camera locked onto the drone node
        self.droneCamera.lookAt(self.drone.node)

        return task.cont if task else None

    def update(self, task):
        dt = globalClock.getDt()
        self.drone.update(dt, DESTINATION_POSITION, SPEED)
        self.drone_label.update()
        self.status_label.setText(self.drone.vertical_state)




        self.update_camera()

        return task.cont

main().run()
