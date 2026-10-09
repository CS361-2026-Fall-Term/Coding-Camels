from direct.showbase.ShowBase import ShowBase
from direct.actor.Actor import Actor
from direct.interval.IntervalGlobal import (
    Sequence,
    LerpPosInterval,
    LerpHprInterval,
)
from direct.gui.DirectGui import DirectFrame, DirectLabel, DirectButton
from direct.gui.OnscreenText import OnscreenText
from panda3d.core import Point3, TextNode


class MyApp(ShowBase):

    def __init__(self):
        ShowBase.__init__(self)

        # ============================================================
        # ENVIRONMENT
        # ============================================================

        self.scene = self.loader.loadModel("models/environment")
        self.scene.reparentTo(self.render)
        self.scene.setScale(0.25)
        self.scene.setPos(-8, 42, 0)

        # ============================================================
        # PLAYER / PANDA
        # ============================================================

        self.actor = Actor(
            "models/panda-model",
            {
                "walk": "models/panda-walk4"
            }
        )

        self.actor.reparentTo(self.render)

        # Panda model is very large without this
        self.actor.setScale(0.005)

        # Starting position
        self.actor.setPos(0, 0, 0)

        # Start walking animation
        self.actor.loop("walk")

        self.accept("space", self.switch_direction)

        # ============================================================
        # CAMERA PIVOT
        # ============================================================

        # The hierarchy is:
        #
        # render
        #   |
        #   +-- actor
        #         |
        #         +-- camera_pivot
        #                 |
        #                 +-- camera
        #
        # Because the pivot is attached to the actor,
        # the camera follows the actor automatically.

        self.camera_pivot = self.actor.attachNewNode(
            "camera_pivot"
        )

        # Put the pivot approximately at the player's head
        self.camera_pivot.setPos(0, 0, 3)

        # ============================================================
        # CAMERA
        # ============================================================

        self.camera.reparentTo(self.camera_pivot)

        # Camera position relative to the pivot.
        #
        # Y = negative means behind the Panda.
        # Z = height of the camera.
        self.camera.setPos(0, -15, 100)

        # Look toward the pivot
        self.camera.lookAt(self.camera_pivot)

        # ============================================================
        # PANDA WALKING
        # ============================================================

        # self.panda_pace = Sequence(
        #     # Walk forward
        #     LerpPosInterval(
        #         self.actor,
        #         13,
        #         Point3(0, 10, 0),
        #         startPos=Point3(0, -10, 0)
        #     ),

        #     # Turn around
        #     LerpHprInterval(
        #         self.actor,
        #         1,
        #         Point3(180, 0, 0)
        #     ),

        #     # Walk back
        #     LerpPosInterval(
        #         self.actor,
        #         13,
        #         Point3(0, -10, 0),
        #         startPos=Point3(0, 10, 0)
        #     ),

        #     # Turn around
        #     LerpHprInterval(
        #         self.actor,
        #         1,
        #         Point3(0, 0, 0)
        #     ),

        #     name="panda-pace"
        # )

        #self.panda_pace.loop()

        # Set the panda's movement speed
        self.speed = 5

        # Listen for the Spacebar
        self.accept("space", self.switch_direction)

        # Start the movement task
        self.taskMgr.add(self.move_panda, "move-panda")


        # ============================================================
        # UI
        # ============================================================

        self.ui_panel = DirectFrame(
            frameColor=(0, 0, 0, 0.6),
            frameSize=(-0.5, 0.5, -0.2, 0.2),
            pos=(0.8, 0, 0.7)
        )

        self.info_label = DirectLabel(
            parent=self.ui_panel,
            text="HP: 100 / 100",
            scale=0.08,
            pos=(0, 0, 0),
            frameColor=(0, 0, 0, 0)
        )

        # ============================================================
        # SCREEN TEXT
        # ============================================================

        self.textObject = OnscreenText(
            text="Example Text",
            pos=(0.99, -0.99),
            scale=0.07,
            fg=(1, 0.5, 0.5, 1),
            align=TextNode.ACenter,
            mayChange=True
        )

        # ============================================================
        # BUTTON
        # ============================================================

        self.button = DirectButton(
            text=(
                "OK",
                "click!",
                "rolling over",
                "disabled"
            ),
            scale=0.05,
            pos=(0, 0, -0.7),
            command=self.setText
        )

    # ================================================================
    # BUTTON CALLBACK
    # ================================================================

    def setText(self):
        self.textObject.setText("Button Clicked")
        #self.panda_pace.loop()

    def switch_direction(self):
        # Turn the panda around by 180 degrees
        self.actor.setH(self.actor.getH() + 180)

    def switch_direction(self):
        # Turn the panda around
        self.actor.setH(self.actor.getH() + 180)


    def move_panda(self, task):
        # Get the time elapsed since the last frame
        dt = globalClock.getDt()

        # Move forward in the direction the panda faces
        self.actor.setY(
            self.actor,
            self.speed * dt
        )

        return task.cont


app = MyApp()
app.run()