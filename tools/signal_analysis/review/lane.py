"""Associate a stationary camera target with the approach lane, without assuming direction."""

from collections import deque

import cv2 as cv
import numpy as np

K = np.array([[1522.0 * 0.75, 0, 672.0], [0, 1522.0 * 0.75, 380.0], [0, 0, 1.0]])
VIEW = np.eye(3)[[1, 2, 0]]
X = np.arange(10.0, 36.0, 5.0)
A = X - X.mean()


def project(rpy, lanes):
    cr, cp, cy = np.cos(rpy)
    sr, sp, sy = np.sin(rpy)
    rot = np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )
    m = K @ VIEW @ rot

    def pixel(p):
        z = m @ p
        if z[2] <= 1e-5:
            raise ValueError("behind")
        return z[:2] / z[2]

    left, right = lanes
    center = (left + right) * 0.5
    slope = center @ A / (A @ A)
    tangent = np.r_[1.0, slope]
    vx, vy = pixel(tangent)
    idx = 4  # 30m
    l, p = [pixel(np.r_[X[idx], c[:, idx]])[0] for c in [left, right]]
    w = right[0] - left[0]
    residual = np.max(abs(center[0] - center[0].mean() - slope[0] * A))
    return (
        vx,
        vy,
        p - l,
        (l + p) * 0.5,
        w[idx],
        residual,
        w.min(),
        w.max(),
        pixel([1.0, 0.0, 0.0])[0],
    )


Y = np.arange(590, 711, 5)


def stripes(gray, vx, vy):
    if not (np.isfinite([vx, vy]).all() and 480 < vx < 850 and 240 < vy < 500):
        return
    # At each depth sample a white stripe with darker surface on both sides.
    # Search by apparent transverse slope, avoid the central arrow and horizontal bars.
    grid = np.linspace(0.65, 1.85, 121)
    scan = cv.blur(gray, (9, 3))[Y - 515].astype(np.float32)
    d = Y - vy
    sides = []
    for sign in (-1, 1):
        col = np.rint(vx - 100 + sign * d[:, None] * grid).astype(int)
        step = np.rint(0.102 * d[:, None]).astype(int)
        idx = np.arange(len(Y))[:, None]
        good = (col > step) & (col < scan.shape[1] - step)
        col = col.clip(step, scan.shape[1] - 1 - step)
        score = scan[idx, col] - np.maximum(
            scan[idx, col - step], scan[idx, col + step]
        )
        mask = (score >= 12) & good
        # Demand most depths agree with one direction on both sides.
        counts = mask.sum(axis=0)
        j = np.argmax(
            counts + np.where(mask, score.clip(0, 30), 0).sum(axis=0) * 0.0008
        )
        sel = mask[:, j]
        if counts[j] < 17 or not sel[:9].any() or not sel[-7:].any():
            return
        if max(counts[abs(grid - grid[j]) > 0.18], default=0) >= 15:
            return
        sides.append(grid[j])
    a, b = sides
    if not (1.72 < a + b < 3.35 and abs(a - b) < 0.48):
        return
    # Check lane width against rough mounted camera height range only.
    # A measured image slope cannot establish the road gradient or turn intent.
    return a, b


def static_view(a, b, lamps):
    if lamps is None or a is None or b is None:
        return False
    gray = lambda x: cv.cvtColor(x[:230], cv.COLOR_BGR2GRAY)
    src, dst = gray(a), gray(b)
    mask = np.ones(src.shape, np.uint8)
    for x, y in lamps:
        cv.rectangle(
            mask, (int(x) - 434, int(y) - 90), (int(x) - 315, int(y) - 30), 0, -1
        )
    pt = cv.goodFeaturesToTrack(src, 80, 0.003, 11, mask=mask, blockSize=5)
    if pt is None or len(pt) < 10:
        return False
    pt = pt.reshape(-1, 1, 2)
    # Exclude vehicle and signal motion from the background check.
    p, ok, err = cv.calcOpticalFlowPyrLK(
        src, dst, pt, None, winSize=(15, 15), maxLevel=1
    )
    if p is None:
        return False
    p = p.reshape(-1, 1, 2)
    back, rok, _ = cv.calcOpticalFlowPyrLK(
        dst, src, p, None, winSize=(15, 15), maxLevel=1
    )
    if back is None:
        return False
    back = back.reshape(-1, 1, 2)
    good = (
        (ok.ravel() == 1)
        & (rok.ravel() == 1)
        & (err.ravel() < 10)
        & (np.linalg.norm(back - pt, axis=2).ravel() < 0.6)
    )
    delta = np.linalg.norm(p - pt, axis=2).ravel()
    close = good & (delta < 2.5)
    if close.sum() < max(8, 0.72 * len(pt)):
        return False
    return bool(np.ptp(pt[close, 0, 0]) > 150 and np.ptp(pt[close, 0, 1]) > 40)


def project_target(centers, width, lane):
    """Infer a lateral consistency interval. Height is an uncertainty sweep, not a surveyed mast."""
    if centers is None or lane is None:
        return None
    vx, vy, center30, span_m = lane
    if (
        not np.isfinite([vx, vy, center30, span_m, width]).all()
        or not 2.4 <= span_m <= 4.4
    ):
        return None
    hits = []
    for j, (x, y) in enumerate(centers):
        dy = vy - y
        if not 40 < dy < 310:
            continue
        # A lamp's red location is offset to the left of the housing centre.
        # Sweep plausible heights above camera and a bounded lens-centre error.
        xs = x + width * np.array([0.27, 0.47])
        ratios = []
        for h in [3.0, 6.0]:
            # Width at target depth = angular elevation x lane width / relative height.
            lane_px = dy * span_m / h
            cx = vx + (center30 - vx) * 30 * dy / (1141.5 * h)
            ratios.extend(abs(xs - cx) / lane_px)
        if max(ratios) < 0.45:
            hits.append((j, float(max(ratios))))
    return hits[0] if len(hits) == 1 else None


class Corridor:
    def __init__(self):
        self.hist = deque()
        self.last = None
        self.lock = None

    def observe(self, p, c, stopped, image=None, lamps=None):
        t = p.t
        if (
            not stopped
            or p.valid != True
            or c.left != 0
            or c.right != 0
            or not np.isfinite(
                [p.vp_x, p.vp_y, p.center_x, p.axis_x, p.width_m, t]
            ).all()
            or abs(p.vp_x - p.axis_x) > 35
        ):
            self.__init__()
            return None, "invalid"
        if self.last is not None and not 0 < t - self.last <= 0.22:
            self.__init__()
        self.last = t
        self.hist.append(p)
        while self.hist and t - self.hist[0].t > 0.85:
            self.hist.popleft()
        painted = [
            a for a in self.hist if np.isfinite([a.stripe_left, a.stripe_right]).all()
        ]
        stripe_ok = (
            len(painted) >= 6
            and len(painted) >= 0.75 * len(self.hist)
            and painted[-1].t == t
            and t - painted[0].t >= 0.35
            and max(np.std([[a.stripe_left, a.stripe_right] for a in painted], axis=0))
            < 0.06
            and abs(p.vp_x - p.axis_x) < 12
            and abs(p.center_x - p.axis_x) < 12
        )
        if p.stable == True:
            lane = (p.smoothed_vp_x, p.vp_y, p.center_x, p.width_m)
            self.lock = t, lane, image
            return lane, "model"
        if stripe_ok:
            # Do not extrapolate a bend using close paint.
            lane = (p.axis_x, p.vp_y, p.axis_x, min(p.width_m, 3.0))
            self.lock = t, lane, image
            return lane, "paint"
        if self.lock is not None:
            prev, lane, background = self.lock
            if (
                0 < t - prev <= 0.50
                and abs(p.vp_x - lane[0]) < 10
                and abs(p.vp_y - lane[1]) < 9
                and abs(p.center_x - lane[2]) < 10
                and abs(p.width_m - lane[3]) < 0.28
                and p.lane_conf >= 0.45
            ):
                return lane, "short-history"
            if (
                0 < t - prev <= 0.9
                and abs(p.vp_x - lane[0]) < 12
                and abs(p.vp_y - lane[1]) < 9
                and abs(p.center_x - lane[2]) < 10
                and abs(p.width_m - lane[3]) < 0.28
                and static_view(background, image, lamps)
            ):
                return lane, "static-background"
            self.lock = None
        return None, "weak"


class Association:
    """Keep assignment on the same pre-green housing. No new target picked at green."""

    def __init__(self):
        self.ref = None
        self.start = None
        self.last = None
        self.sealed = False

    def observe(self, t, pair, anchor, lane, red_stamp):
        fit = (
            project_target(pair, anchor[2] - anchor[0], lane)
            if anchor is not None
            else None
        )
        if fit is None or red_stamp is None:
            self.__init__()
            return
        side, error = fit
        point = pair[side]
        if self.last is not None and (
            not 0 < t - self.last <= 0.22 or abs(point - self.ref).max() > 4
        ):
            self.__init__()
        if self.ref is None and t != red_stamp:
            return
        self.last = t
        if t == red_stamp:
            if self.start is None:
                self.start = t
                self.ref = point.copy()
            if t - self.start >= 0.35:
                self.sealed = True
        if self.sealed:
            return float(self.ref[0]), float(self.ref[1]), error
