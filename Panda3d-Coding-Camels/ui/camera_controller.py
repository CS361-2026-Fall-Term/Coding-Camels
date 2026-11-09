"""Operator view: chase camera or sensor camera, toggled with V.

Also handles operator-facing sensor controls:
    Arrow keys   Aim the sensor (yaw + pitch, gimbal-limited)
    Wheel        Zoom the sensor FOV
    - / =        Keyboard fallback for zoom (=-zooms in, --zooms out)
    V            Toggle chase / sensor view
"""
from panda3d.core import LineSegs, TransparencyAttrib


class CameraController:
    SENSOR_ROTATE_SPEED = 90.0     # deg/s, arrow-key aim
    SENSOR_ZOOM_KEY_RATE = 20.0    # deg FOV / s, held
    SENSOR_ZOOM_WHEEL_STEP = 3.0   # deg FOV per wheel notch

    def __init__(
        self,
        base,
        drone,
        camera_sensor,
        chase_offset,
        chase_fov=90.0,
        chase_near=0.1,
        chase_far=50000.0,
        debug=None,
    ):
        self.base = base
        self.drone = drone
        self.camera_sensor = camera_sensor
        self.chase_offset = chase_offset
        self.chase_fov = chase_fov
        self.chase_near = chase_near
        self.chase_far = chase_far
        self.debug = debug
        self.mode = "chase"

        self._keys = {
            "yaw_left": False, "yaw_right": False,
            "pitch_up": False, "pitch_down": False,
            "fov_in": False, "fov_out": False,
        }

        self._build_crosshair()
        self._apply_chase()
        self._bind_input()

    # ------------------------------------------------------------------
    # INPUT BINDING
    # ------------------------------------------------------------------

    def _bind_input(self):
        self.base.accept("v", self.toggle)

        bindings = {
            "arrow_left": "yaw_left", "arrow_right": "yaw_right",
            "arrow_up": "pitch_up", "arrow_down": "pitch_down",
            # = zooms in (narrows FOV), - zooms out (widens FOV).
            "=": "fov_in", "-": "fov_out",
        }
        for key, action in bindings.items():
            self.base.accept(key, self._set_key, [action, True])
            self.base.accept(key + "-up", self._set_key, [action, False])

        self.base.accept("wheel_up", self._on_wheel_up)
        self.base.accept("wheel_down", self._on_wheel_down)

    def _set_key(self, action, value):
        if action in self._keys:
            self._keys[action] = value

    def _on_wheel_up(self):
        """Wheel up = zoom in (narrower FOV)."""
        self.camera_sensor.adjust_fov(-self.SENSOR_ZOOM_WHEEL_STEP)
        self._after_zoom()

    def _on_wheel_down(self):
        """Wheel down = zoom out (wider FOV)."""
        self.camera_sensor.adjust_fov(self.SENSOR_ZOOM_WHEEL_STEP)
        self._after_zoom()

    # ------------------------------------------------------------------
    # PER-FRAME UPDATE
    # ------------------------------------------------------------------

    def update(self, dt):
        dt = min(dt, 0.05)
        self._apply_aim_input(dt)
        # Posing happens inside CameraSensor.scan(), called from App.update.

    def _apply_aim_input(self, dt):
        speed = self.SENSOR_ROTATE_SPEED * dt
        dyaw = 0.0
        dpitch = 0.0
        if self._keys["yaw_left"]:   dyaw += speed
        if self._keys["yaw_right"]:  dyaw -= speed
        if self._keys["pitch_up"]:   dpitch += speed
        if self._keys["pitch_down"]: dpitch -= speed

        is_aiming = bool(dyaw or dpitch)
        self.camera_sensor.set_aiming(is_aiming)
        if is_aiming:
            self.camera_sensor.adjust_aim(dyaw, dpitch)

        # zoom (unchanged)
        zoom_rate = self.SENSOR_ZOOM_KEY_RATE * dt
        zoomed = False
        if self._keys["fov_in"]:
            self.camera_sensor.adjust_fov(-zoom_rate)
            zoomed = True
        if self._keys["fov_out"]:
            self.camera_sensor.adjust_fov(zoom_rate)
            zoomed = True
        if zoomed:
            self._after_zoom()

    def _after_zoom(self):
        """Sync camera lens (if in sensor mode) and rebuild frustum visual."""
        if self.mode == "sensor":
            self._sync_cam_lens_to_sensor()
        if self.debug is not None:
            self.debug.rebuild_frustum()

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
        self.base.camLens.set_fov(self.chase_fov)
        self.base.camLens.set_near_far(self.chase_near, self.chase_far)
        self._apply_window_aspect()
        self.crosshair.hide()

    def _apply_sensor(self):
        self.mode = "sensor"
        cam = self.base.camera
        cam.reparentTo(self.camera_sensor.detection_rig)
        cam.setPos(0, 0, 0)
        cam.setHpr(0, 0, 0)   # rig's +Y = lens +Y; camera renders along its -Y
        self._sync_cam_lens_to_sensor()
        self.crosshair.show()

    def _sync_cam_lens_to_sensor(self):
        sensor = self.camera_sensor.detection_lens
        h_fov = sensor.getFov().getX()
        v_fov = sensor.getFov().getY()
        self.base.camLens.set_fov(h_fov, v_fov)
        self.base.camLens.set_near_far(sensor.getNear(), sensor.getFar())

    def _apply_window_aspect(self):
        w = self.base.win.getXSize()
        h = self.base.win.getYSize()
        if h > 0:
            self.base.camLens.set_aspect_ratio(w / h)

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
