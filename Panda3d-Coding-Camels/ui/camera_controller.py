"""Operator view: chase camera or sensor camera, toggled with V.

Two modes:
    chase   — third-person from CAMERA_OFFSET, looking at the drone
    sensor  — first-person from the detection rig, looking where the
              camera sensor points. Crosshair marks screen center.

The sensor mode camera is parented to `camera_sensor.detection_rig`, so
it inherits the sensor's world pose. The 180° HPR flip is required because
Panda3D cameras look down -Y while PerspectiveLens frustums open along +Y.
"""
from panda3d.core import LineSegs, TransparencyAttrib, Vec3


class CameraController:
    def __init__(
        self,
        base,
        drone,
        detection_rig,
        detection_lens,
        chase_offset,
        chase_fov=90.0,
        chase_near=0.1,
        chase_far=50000.0,
    ):
        self.base = base
        self.drone = drone
        self.detection_rig = detection_rig
        self.detection_lens = detection_lens
        self.chase_offset = chase_offset
        self.chase_fov = chase_fov
        self.chase_near = chase_near
        self.chase_far = chase_far
        self.mode = "chase"

        self._build_crosshair()
        self._apply_chase()
        base.accept("v", self.toggle)

    # ------------------------------------------------------------------
    # MODES
    # ------------------------------------------------------------------

    def toggle(self):
        if self.mode == "chase":
            self._apply_sensor()
        else:
            self._apply_chase()
        print(f"View: {self.mode}")

    def _apply_chase(self):
        self.mode = "chase"
        cam = self.base.camera
        cam.reparentTo(self.drone.node)
        cam.set_pos(*self.chase_offset)
        cam.lookAt(self.drone.node)
        lens = self.base.camLens
        lens.set_fov(self.chase_fov)
        lens.set_near_far(self.chase_near, self.chase_far)
        self.crosshair.hide()

    def _apply_sensor(self):
        self.mode = "sensor"
        cam = self.base.camera
        cam.reparentTo(self.base.render)   # NOT the rig
        self._update_sensor_camera()
        lens = self.base.camLens
        lens.set_fov(self.detection_lens.getFov().getY())
        lens.set_near_far(
            self.detection_lens.getNear(),
            self.detection_lens.getFar(),
        )
        self.crosshair.show()

    def _update_sensor_camera(self):
        """Place the camera at the rig, look along the rig's +Y (frustum axis)."""
        rig = self.detection_rig
        cam = self.base.camera
        rig_pos = rig.getPos(self.base.render)
        rig_forward = rig.getQuat(self.base.render).getForward()   # rig's +Y in world
        cam.setPos(self.base.render, rig_pos)
        cam.lookAt(rig_pos + rig_forward * 100)

    def update(self):
        """Called every frame from App.update. Keeps the sensor camera synced."""
        if self.mode == "sensor":
            self._update_sensor_camera()

    # ------------------------------------------------------------------
    # CROSSHAIR
    # ------------------------------------------------------------------

    def _build_crosshair(self):
        ls = LineSegs()
        ls.setThickness(2)
        ls.setColor(1, 1, 1, 0.85)

        gap = 0.005
        length = 0.015
        for dx, dz in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            ls.moveTo(dx * gap, 0, dz * gap)
            ls.drawTo(dx * (gap + length), 0, dz * (gap + length))

        self.crosshair = self.base.aspect2d.attachNewNode(ls.create())
        self.crosshair.setTransparency(TransparencyAttrib.MAlpha)
        self.crosshair.setLightOff()
        self.crosshair.setDepthTest(False)
        self.crosshair.setDepthWrite(False)
        self.crosshair.setBin("fixed", 200)
        self.crosshair.hide()
