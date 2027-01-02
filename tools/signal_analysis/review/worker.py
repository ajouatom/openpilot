"""Low-priority image analysis. Subscribe only. No control publishers or camera files."""

import json
import mmap
import os
import socket
import sys
import time
from collections import deque
from types import SimpleNamespace as NS

import cv2 as cv
import numpy as np

from .lane import X, project, stripes
from .observe import Review
from .recheck import warmup
from .transport import OFFSET, PAINT, SIZE, UPPER


def recent(sm, k, t, limit):
    return sm.valid[k] and 0 <= t - sm.logMonoTime[k] * 1e-9 <= limit


def context(sm, t):
    if not (recent(sm, "carState", t, 0.12) and recent(sm, "longitudinalPlan", t, 0.2)):
        return NS(eligible=False)
    car = sm["carState"]
    plan = sm["longitudinalPlan"]
    lead = sm["radarState"].leadOne
    return NS(
        eligible=bool(
            car.canValid
            and str(car.gearShifter) == "drive"
            and not (
                plan.signalDetectionSuspended
                or car.gasPressed
                or car.brakePressed
                or car.steeringPressed
            )
        ),
        speed=car.vEgo,
        plan=plan.xState == 3 and plan.trafficState == 1,
        green=plan.signalObservationColor in (2, 3),
        radar_ok=recent(sm, "radarState", t, 0.16),
        lead=lead.status,
        distance=lead.dRel,
        relative=lead.vRel,
        left=car.leftBlinker,
        right=car.rightBlinker,
    )


class LaneHistory:
    def __init__(self):
        self.points = deque(maxlen=40)

    def read(self, sm, t, paint):
        bad = NS(valid=False, t=t)
        if not (
            recent(sm, "liveCalibration", t, 0.65)
            and recent(sm, "roadCameraState", t, 0.2)
            and recent(sm, "modelV2", t, 0.15)
        ):
            return bad
        cal = sm["liveCalibration"]
        model = sm["modelV2"]
        if (
            str(cal.calStatus) != "calibrated"
            or len(cal.rpyCalib) != 3
            or str(sm["roadCameraState"].sensor) != "os04c10"
            or len(model.laneLines) < 3
            or len(model.laneLineProbs) < 3
            or not 0 <= t - model.timestampEof * 1e-9 < 0.22
        ):
            return bad
        conf = min(model.laneLineProbs[1], model.laneLineProbs[2])
        lanes = []
        for j in (1, 2):
            line = model.laneLines[j]
            x = np.array(line.x)
            if (
                len(x) < 4
                or len(line.y) != len(x)
                or len(line.z) != len(x)
                or x[0] > X[0]
                or x[-1] < X[-1]
                or not np.all(np.diff(x) > 0)
            ):
                return bad
            lanes.append(np.array([np.interp(X, x, line.y), np.interp(X, x, line.z)]))
        try:
            row = project(cal.rpyCalib, lanes)
        except ValueError:
            return bad
        vx, vy, _, center, width, res, wmin, wmax, axis = row
        if not (
            np.isfinite([conf, *row]).all()
            and 2.4 <= wmin <= wmax <= 4.4
            and wmax - wmin < 0.65
            and res < 0.28
            and abs(vx - axis) < 115
            and abs(vy - 380) < 140
        ):
            return bad
        ts = sm.logMonoTime["modelV2"] * 1e-9
        if not self.points or ts > self.points[-1][0]:
            self.points.append((ts, vx, conf))
        while self.points and self.points[0][0] < t - 1.5:
            self.points.popleft()
        good = [x for x in self.points if x[2] >= 0.60]
        mid = np.median([x[1] for x in good]) if good else vx
        stable = (
            conf >= 0.6
            and len(good) >= 10
            and len(good) >= len(self.points) * 0.72
            and good[-1][0] - good[0][0] >= 0.45
            and np.std([x[1] for x in good]) < 9
            and abs(vx - mid) < 12
        )
        marks = (
            stripes(cv.cvtColor(paint, cv.COLOR_RGB2GRAY), axis, vy)
            if paint is not None
            else None
        )
        left, right = marks or (np.nan, np.nan)
        return NS(
            valid=True,
            t=t,
            vp_x=vx,
            vp_y=vy,
            axis_x=axis,
            center_x=center,
            width_m=width,
            lane_conf=conf,
            stable=stable,
            smoothed_vp_x=mid,
            stripe_left=left,
            stripe_right=right,
        )


def run(sock, buf, sm, event):
    upper = np.ndarray(UPPER, dtype=np.uint8, buffer=buf)
    paint = np.ndarray(PAINT, dtype=np.uint8, buffer=buf, offset=OFFSET)
    session = last = None
    logged = 0.0
    counts = {}
    extra_frames = []
    worst = 0.0
    previous = None
    while True:
        sock.send(b"+")
        msg = sock.recv(4096)
        if not msg:
            return
        start = time.monotonic_ns() * 1e-9
        cpu = time.process_time()
        key, eof, frame, stopped, tracks, skipped = json.loads(msg)
        stamp = eof * 1e-9
        if not 0 <= start - stamp < 0.2:
            last = None
            continue
        sm.update(0)
        c = context(sm, (time.monotonic_ns() * 1e-9))
        if not c.eligible:
            last = None
            continue
        if key != session or last is None or not 0 < stamp - last <= 0.22:
            session = key
            lanes = LaneHistory()
            review = Review()
            extra_frames = []
            previous = None
            counts = {}
            worst = 0.0
        last = stamp
        projected = (
            lanes.read(sm, (time.monotonic_ns() * 1e-9), paint if stopped else None)
            if abs(c.speed) < 0.1
            else None
        )
        data = review.step(
            stamp, cv.cvtColor(upper, cv.COLOR_RGB2BGR), tracks, c, projected
        )
        elapsed = (time.monotonic_ns() * 1e-9) - start
        worst = max(worst, elapsed)
        if data and start + elapsed - stamp < 0.25:
            for k, v in data.items():
                if isinstance(v, bool) and v:
                    counts[k] = counts.get(k, 0) + 1
                if k == "source" and v != "none":
                    counts[v] = counts.get(v, 0) + 1
            counts["processed"] = counts.get("processed", 0) + 1
            if data.get("extra_red"):
                extra_frames.append(frame)
                extra_frames = extra_frames[-32:]
            # Emit transitions promptly, but cap noisy scenes at five events/sec.
            signature = tuple(
                data.get(k)
                for k in ("source", "memory", "aligned", "arrow", "round", "tail")
            )
            if start - logged >= 1.0 or (
                signature != previous and start - logged >= 0.2
            ):
                previous = signature
                event(
                    "signalReview",
                    frame_id=frame,
                    skipped=skipped,
                    diagnostic_only=True,
                    max_work_ms=round(1000 * worst, 2),
                    extra_red_frames=extra_frames,
                    review_age_ms=round(1000 * (start + elapsed - stamp), 2),
                    samples=counts,
                    latest=data,
                )
                counts = {}
                worst = 0.0
                extra_frames = []
                logged = start
        # Limit the analysis to at most a quarter of one CPU on sustained work.
        time.sleep(
            max(
                0.0,
                4 * (time.process_time() - cpu)
                - ((time.monotonic_ns() * 1e-9) - start),
            )
        )


if __name__ == "__main__":
    cv.setNumThreads(1)
    cv.ocl.setUseOpenCL(False)
    os.nice(19)
    warmup()
    from openpilot.cereal import messaging
    from openpilot.common.swaglog import cloudlog

    sm = messaging.SubMaster(
        [
            "carState",
            "radarState",
            "longitudinalPlan",
            "modelV2",
            "liveCalibration",
            "roadCameraState",
        ]
    )
    with (
        socket.socket(fileno=int(sys.argv[1])) as sock,
        mmap.mmap(int(sys.argv[2]), SIZE, access=mmap.ACCESS_READ) as buf,
    ):
        run(sock, buf, sm, cloudlog.event)
