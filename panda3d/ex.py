from math import pi, sin, cos
from direct.showbase.ShowBase import ShowBase
from direct.task import Task
from direct.actor.Actor import Actor
from direct.interval.IntervalGlobal import Sequence
from direct.interval.IntervalGlobal import LerpPosInterval, LerpHprInterval
from panda3d.core import Point3, TextNode
from direct.gui.OnscreenText import OnscreenText
from direct.gui.DirectGui import DirectFrame, DirectLabel, DirectButton


class MyApp(ShowBase):

    def __init__(self):
        ShowBase.__init__(self)

        # Load and play your 3D animation
        self.character = Actor("models/panda-model", {"walk": "models/panda-walk"})
        self.character.reparentTo(self.render)
        self.character.loop("walk")
        self.camera.setPos(0, -20, 3)
        
        # Create a UI box/container on top of the window
        self.ui_panel = DirectFrame(
            frameColor=(0, 0, 0, 0.6), # Semi-transparent black background
            frameSize=(-0.5, 0.5, -0.2, 0.2), # Bounds (left, right, bottom, top)
            pos=(0.8, 0, 0.7)          # Position on screen
        )
        
        # Add a label inside that UI panel
        self.info_label = DirectLabel(
            parent=self.ui_panel,
            text="HP: 100 / 100",
            scale=0.08,
            pos=(0, 0, 0),
            frameColor=(0, 0, 0, 0)   # Transparent label background
        )

        # Add some text
        bk_text = "Example Text"
        textObject = OnscreenText(text=bk_text, pos=(0.99,-0.99), scale=0.07,
                          fg=(1, 0.5, 0.5, 1), align=TextNode.ACenter,
                          mayChange=1)


        # Load the environment model.
        self.scene = self.loader.loadModel("models/environment")
        # Reparent the model to render.
        self.scene.reparentTo(self.render)
        # Apply scale and position transforms on the model.
        self.scene.setScale(0.25, 0.25, 0.25)
        self.scene.setPos(-8, 42, 0)

        # Add the spinCameraTask procedure to the task manager.
        self.taskMgr.add(self.spinCameraTask, "SpinCameraTask")

        # Load and transform the panda actor.
        self.pandaActor = Actor("models/panda-model",
                                {"walk": "models/panda-walk4"})
        self.pandaActor.setScale(0.005, 0.005, 0.005)
        self.pandaActor.reparentTo(self.render)
        # Loop its animation.
        self.pandaActor.loop("walk")

             # Create the sequence of lerp intervals needed for the panda to
        # walk back and forth.
        self.panda_pace = Sequence(
            LerpPosInterval(self.pandaActor, 13,
                            Point3(0, -10, 0), startPos=Point3(0, 10, 0)),
            LerpHprInterval(self.pandaActor, 3,
                            Point3(180, 0, 0), startHpr=Point3(0, 0, 0)),

            LerpPosInterval(self.pandaActor, 13,
                            Point3(0, 10, 0), startPos=Point3(0, -10, 0)),
            LerpHprInterval(self.pandaActor, 3,
                            Point3(0, 0, 0), startHpr=Point3(180, 0, 0)),
            name="panda-pace"
        )
        self.panda_pace.loop()

         
    # Define a procedure to move the camera.
    def spinCameraTask(self, task):
        angleDegrees = task.time * 6.0
        angleRadians = angleDegrees * (pi / 180.0)
        self.camera.setPos(20 * sin(angleRadians), -20 * cos(angleRadians), 3)
        self.camera.setHpr(angleDegrees, 0, 0)
        return Task.cont

    #    Callback function to set  text
    def setText(self):
        bk_text = "Button Clicked"
        textObject.setText(bk_text)

    # Add button
    b = DirectButton(text=("OK", "click!", "rolling over", "disabled"),
                 scale=.05, command=setText)    


app = MyApp()
app.run()