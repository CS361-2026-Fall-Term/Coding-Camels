from panda3d.core import loadPrcFileData
from direct.showbase.ShowBase import ShowBase
from panda3d.core import AmbientLight, DirectionalLight

# Force Panda3D to load the Assimp loader module inline
loadPrcFileData("", "load-file-type p3assimp")

class MyApp(ShowBase):
    def __init__(self):
        super().__init__()
        
        # Create an ambient light (fills in dark shadows)
        alight = AmbientLight('alight')
        alight.setColor((0.5, 0.5, 0.5, 1))
        alnp = self.render.attachNewNode(alight)
        self.render.setLight(alnp)

        # Create a directional light (acts like the sun)
        dlight = DirectionalLight('dlight')
        dlight.setColor((0.8, 0.8, 0.8, 1))
        dlnp = self.render.attachNewNode(dlight)
        dlnp.setHpr(0, -60, 0) # Angle the light down
        self.render.setLight(dlnp)


        # Now you can load your .obj file directly (using Unix paths)
        self.my_model = self.loader.loadModel("objs/landscape.obj")
        self.my_model.setTwoSided(True)
        self.my_model.reparentTo(self.render)
        self.my_model.setPos(0, 0, 0)   # Move it 30 units in front of the camera
        self.my_model.setScale(1.0) 

        self.cam.setPos(0, -10, 0)

app = MyApp()
app.run()