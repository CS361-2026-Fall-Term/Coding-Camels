from math import pi, sin, cos
from direct.showbase.ShowBase import ShowBase
from direct.task import Task
from direct.actor.Actor import Actor
from direct.interval.IntervalGlobal import Sequence
from panda3d.core import Point3


class MyApp(ShowBase):

    def __init__(self):
        ShowBase.__init__(self)

        # Load the environment model.
        self.scene = self.loader.loadModel("models/environment")
        # Reparent the model to render.
        self.scene.reparentTo(self.render)
        # Apply scale and position transforms on the model.
        self.scene.setScale(0.25, 0.25, 0.25)
        self.scene.setPos(-8, 42, 0)

        # Disable the camera trackball controls.
        self.disableMouse()

        # Load and transform the panda actor.
        self.pandaActor = Actor("models/panda-model",
                                {"walk": "models/panda-walk4"})
        self.pandaActor.setScale(0.005, 0.005, 0.005)
        self.pandaActor.reparentTo(self.render)
        self.taskMgr.add(self.followPandaTask, "FollowPandaTask")
        self.pandaActor.setHpr(Point3(-90, 0, 0)) # how do i make it start at a different angle? i want it to start facing the camera, but it starts facing away from the camera. how do i fix this?
        
        # Panda's destination
        self.target = Point3(-15, 0, 0)

        # Simulated obstacle position
        self.obstaclePos = Point3(-7.5, 0, 0)

        # Sensor settings
        self.detectionRange = 4.0
        self.avoidanceY = -4.0
        self.obstacleDetected = False

        # Add a visible obstacle
        self.obstacle = self.loader.loadModel("models/box")
        self.obstacle.reparentTo(self.render)
        self.obstacle.setPos(self.obstaclePos)
        self.obstacle.setScale(1.5)
        self.obstacle.setColor(1, 0, 0, 1)

        # Start movement and camera tasks
        self.taskMgr.add(self.movePandaTask, "MovePandaTask")
        self.taskMgr.add(self.followPandaTask, "FollowPandaTask")
        
    def movePandaTask(self, task):
        dt = globalClock.getDt()
        pos = self.pandaActor.getPos()

        # 1. Sense the distance to the obstacle.
        dxObstacle = self.obstaclePos.x - pos.x
        dyObstacle = self.obstaclePos.y - pos.y

        distance = (dxObstacle**2 + dyObstacle**2)**0.5

        # 2. Decide whether to avoid it.
        if distance < self.detectionRange:
            if not self.obstacleDetected:
                print("Obstacle detected!")

            self.obstacleDetected = True
        else:
            self.obstacleDetected = False

        # 3. Choose a movement direction.
        targetY = self.target.y

        if self.obstacleDetected:
            targetY = self.avoidanceY

        # Once past the obstacle, return to the target's path.
        if pos.x < self.obstaclePos.x - 2:
            targetY = self.target.y

        dx = self.target.x - pos.x
        dy = targetY - pos.y

        # 4. Move toward the chosen position.
        speed = 2.0
        moveX = 0
        moveY = 0

        if abs(dx) > 0.1:
            moveX = (dx / abs(dx)) * speed * dt

        if abs(dy) > 0.1:
            moveY = (dy / abs(dy)) * speed * dt

        newX = pos.x + moveX
        newY = pos.y + moveY

        # Don't overshoot the target on the X-axis.
        if dx < 0:
            newX = max(newX, self.target.x)
        else:
            newX = min(newX, self.target.x)

        self.pandaActor.setPos(newX, newY, pos.z)

        # Face the direction of travel along X.
        if abs(dx) > 0.1:
            self.pandaActor.setH(-90 if dx < 0 else 90)

        # 5. Finish when the target is reached.
        if abs(newX - self.target.x) < 0.1 and abs(newY - self.target.y) < 0.1:
            print("Target reached!")
            return Task.done

        return Task.cont

    def followPandaTask(self, task):
        pandaPos = self.pandaActor.getPos()

        # Keep the camera behind and above the panda
        self.camera.setPos(
            pandaPos.x, # offset for left/right movement
            pandaPos.y - 20, # offset for forward/backward movement
            pandaPos.z + 5 # offset for up/down movement
        )
        # Make the camera look at the panda
        self.camera.lookAt(self.pandaActor)
        return Task.cont

app = MyApp()
app.run()