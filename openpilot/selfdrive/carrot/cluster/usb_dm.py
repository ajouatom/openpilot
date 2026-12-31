"""Read-only DM expression shared by direct USB and the Jetson HUD publisher."""
import time

from openpilot.selfdrive.ui.dm_preview import PREVIEW_MAX_AGE, eye_expression, preview_state, sample_fresh, smooth_expression


class EyeSource:
    def __init__(self):
        from openpilot.cereal import messaging
        from openpilot.common.params import Params
        self.sm = messaging.SubMaster(["selfdriveState", "driverMonitoringState", "driverStateV2"])
        self.params = Params()
        self.started = self.updated = self.progress = self.next_read = 0.
        self.frame = self.expression = self.side = None
        self.always = False

    def sample(self):
        sm = self.sm
        sm.update(0)
        now = time.monotonic()
        if now >= self.next_read:
            self.always = self.params.get_bool("AlwaysOnDM")
            self.next_read = now + 1

        def fresh(name):
            stamp = sm.logMonoTime[name] * 1e-9
            return sm.valid[name] and sm.alive[name] and stamp > self.started and sample_fresh(now, stamp)

        if now - self.updated >= PREVIEW_MAX_AGE:
            self.expression = self.frame = None
            self.started = now
        dt = now - self.updated
        self.updated = now
        monitor, camera = "driverMonitoringState", "driverStateV2"
        dm, model = sm[monitor], sm[camera]
        if not (self.always or (fresh("selfdriveState") and sm["selfdriveState"].enabled)) or (fresh(monitor) and dm.dm2Disabled):
            self.expression = self.frame = None
            return None
        if fresh(camera) and model.frameId != self.frame:
            self.frame, self.progress = model.frameId, now
        moving = fresh(camera) and sample_fresh(now, self.progress)
        vision = dm.visionPolicyState
        state = preview_state(monitoring_fresh=fresh(monitor), camera_unavailable=dm.cameraUnavailable,
                              driver_fresh=moving, face_detected=vision.faceDetected, distracted=vision.isDistracted,
                              lockout=dm.lockout or dm.alwaysOnLockout, wheel_policy=str(dm.activePolicy) == "wheeltouch")
        label = state.label
        if moving and vision.faceDetected and not dm.cameraUnavailable and state.kind in ("tracking", "warning"):
            driver = model.rightDriverData if dm.isRHD else model.leftDriverData
            prev = self.expression if self.side == dm.isRHD else None
            self.side = dm.isRHD
            self.expression = e = smooth_expression(prev, eye_expression(driver), dt)
            if state.kind == "tracking" and not (e.left_known or e.right_known):
                label = "DM EYES?"
            # Only forward display values. A delayed packet cannot extend the camera lifetime.
            oldest = min(sm.logMonoTime[monitor] * 1e-9, sm.logMonoTime[camera] * 1e-9, self.progress)
            ttl = round(max(0., PREVIEW_MAX_AGE - (now - oldest)), 3)
            return (ttl, label, round(e.x, 2), round(e.y, 2),
                    round(e.left_open, 2) if e.left_known else None, round(e.right_open, 2) if e.right_known else None)
        self.expression = None
        return (PREVIEW_MAX_AGE, label, 0, 0, None, None)
