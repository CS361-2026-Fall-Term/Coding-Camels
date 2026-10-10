
from direct.showbase.ShowBase import ShowBase
from direct.task import Task
from direct.actor.Actor import Actor
from panda3d.core import Point3, LineSegs


class MyApp(ShowBase):

    def __init__(self):
        ShowBase.__init__(self)

        # Load the environment.
        self.scene = self.loader.loadModel("models/environment")
        self.scene.reparentTo(self.render)
        self.scene.setScale(0.25, 0.25, 0.25)
        self.scene.setPos(-8, 42, 0)

        # make it so the user cannot control the camera with the mouse
        self.disableMouse()

        # Targets for the panda to move between.
        self.pointA = Point3(20, 0, 0)
        self.pointB = Point3(-20, 0, 0)
        self.target = self.pointB

        # Create the panda + animation.
        self.pandaActor = Actor(
            "models/panda-model",
            {"walk": "models/panda-walk4"}
        )
        self.pandaActor.setScale(0.005)
        self.pandaActor.reparentTo(self.render)
        self.pandaActor.setPos(self.pointA)
        self.pandaActor.loop("walk")

        # Two obstacles on the panda's route.
        self.obstaclePositions = [
            Point3(8, 0, 0),
            Point3(-5, 0, 0)
        ]

        self.obstacles = []

        # Create the obstacles in the scene.
        for obstaclePos in self.obstaclePositions:
            obstacle = self.loader.loadModel("models/box")
            obstacle.reparentTo(self.render)

            obstacle.setPos(
                obstaclePos.x,
                obstaclePos.y,
                0
            )

            # Stretch the box along X to make a rectangle.
            obstacle.setScale(2.5, 1.0, 1.5)
            obstacle.setColor(1, 0, 0, 1)

            self.obstacles.append(obstacle)

        # Lidar size settings.
        self.lidarRange = 4.0
        self.lidarWidth = 1.5
        
        # Obstacle dimensions.
        self.obstacleHalfLength = 2.5  # half of the box's X size
        self.obstacleHalfWidth = 0.5   # half of the box's Y size

        # Visual representation of the lidar detection area.
        self.lidarVisual = None

        # Navigation settings.
        self.speed = 2.0 # speed of the panda 
        self.avoidanceY = -4.0 # how far to move away from the obstacle when avoiding
        self.clearance = 3.0 # how far past the obstacle to move before returning to the route (straight line)

        # Avoidance states:
        # "following", "avoiding", "returning"
        self.navigationState = "following"
        self.activeObstacle = None

        self.taskMgr.add(
            self.movePandaTask,
            "MovePandaTask"
        )
        self.taskMgr.add(
            self.followPandaTask,
            "FollowPandaTask"
        )

    def updateLidarVisual(self, pos, directionX, obstacleDetected):
        # Remove the previous frame's lidar visualization.
        if self.lidarVisual:
            self.lidarVisual.removeNode()

        # Red when an obstacle is detected; green otherwise.
        lines = LineSegs()
        if obstacleDetected:
            lines.setColor(1, 0, 0, 1) # red
        else:
            lines.setColor(0, 1, 0, 1) # green -- r,g,b,a

        lines.setThickness(3)

        # Define the rectangular detection area.
        startX = pos.x
        endX = pos.x + directionX * self.lidarRange
        leftY = pos.y - self.lidarWidth
        rightY = pos.y + self.lidarWidth
        z = 0.3

        # Draw the four edges of the rectangle.
        lines.moveTo(startX, leftY, z)
        lines.drawTo(endX, leftY, z)
        lines.drawTo(endX, rightY, z)
        lines.drawTo(startX, rightY, z)
        lines.drawTo(startX, leftY, z)

        # Attach the new lines to the scene.
        self.lidarVisual = self.render.attachNewNode(
            lines.create()
        )

    def movePandaTask(self, task):
        time = self.clock.getDt() # dt = delta time (the time since the last frame)
        pos = self.pandaActor.getPos() # get position of the panda

        # difference between the panda's position and the target's position (for direction)
        dx = self.target.x - pos.x
        directionX = 1 if dx > 0 else -1

        # Check the obstacles that are in front of the panda.
        obstaclesAhead = []

        for obstaclePos in self.obstaclePositions:
            # Find the obstacle's near edge based on travel direction.
            if directionX < 0:
                nearEdgeX = obstaclePos.x + self.obstacleHalfLength # bc it checks center of obstacle by default
            else:
                nearEdgeX = obstaclePos.x - self.obstacleHalfLength

            # Distance from the panda to that near edge.
            forwardDistance = (nearEdgeX - pos.x) * directionX

            # Distance between the edges of the panda's route and obstacle (side to side).
            sideDistance = max(
                0,
                abs(obstaclePos.y - pos.y) - self.obstacleHalfWidth
            )

            # check to see if the obstacle is within the lidar's detection area
            if (
                0 < forwardDistance < self.lidarRange
                and sideDistance < self.lidarWidth
            ):
                # if it is, add it to the list of detected obstacles
                obstaclesAhead.append(
                    (forwardDistance, obstaclePos)
                )

        # update the visual representation of the lidar detection area after moving the panda and checking for obstacles
        self.updateLidarVisual(
            pos,
            directionX,
            len(obstaclesAhead) > 0
        )

        # Choose the nearest detected obstacle.
        if self.navigationState == "following" and obstaclesAhead: # if it is going straight and there are obstacles ahead, it will go into avoidance mode
            obstaclesAhead.sort(key=lambda item: item[0])
            self.activeObstacle = obstaclesAhead[0][1]
            self.navigationState = "avoiding"

            print("LIDAR: Obstacle detected!")

        # Decide which Y-coordinate to move toward.
        if self.navigationState == "avoiding":
            targetY = self.avoidanceY

            # Once past the obstacle, return to the route.
            obstaclePassed = (
                (self.activeObstacle.x - pos.x) * directionX
                < -self.clearance
            )

            if obstaclePassed:
                self.navigationState = "returning"
                print("Obstacle passed; returning to route.")

        elif self.navigationState == "returning":
            targetY = 0

            # Once back on the route, resume sensing.
            if abs(pos.y) < 0.15:
                self.navigationState = "following"
                self.activeObstacle = None
                print("Back on route; lidar active.")

        else: # following and no obstacles detected
            targetY = 0

        # Move toward the endpoint.
        stepX = self.speed * time
        newX = pos.x + directionX * stepX

        # prevents the panda from overshooting the target on the X-axis
        if directionX < 0:
            newX = max(newX, self.target.x)
        else:
            newX = min(newX, self.target.x)

        # Move toward the selected Y-coordinate.
        dy = targetY - pos.y
        stepY = self.speed * time
        newY = pos.y + max(-stepY, min(stepY, dy))

        self.pandaActor.setPos(newX, newY, pos.z)

        # Face the horizontal direction of travel.
        self.pandaActor.setH(
            -90 if directionX < 0 else 90
        )

        # Switch endpoints and reset navigation state.
        if abs(newX - self.target.x) < 0.01:
            if self.target == self.pointB:
                self.target = self.pointA
            else:
                self.target = self.pointB

            self.navigationState = "following"
            self.activeObstacle = None

            print("Switching direction!")

        return Task.cont

    # ensures the camera follows the panda as it moves around the scene
    def followPandaTask(self, task):
        pandaPos = self.pandaActor.getPos()

        self.camera.setPos(
            pandaPos.x,
            pandaPos.y - 20,
            pandaPos.z + 5
        )
        self.camera.lookAt(self.pandaActor)

        return Task.cont


app = MyApp()
app.run()