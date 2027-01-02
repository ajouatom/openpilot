"""Paired and single lamp observations in a 610x370 BGR crop at (400, 60)."""

from collections import deque
from dataclasses import dataclass
from functools import lru_cache
from itertools import combinations
from math import isfinite

import cv2 as cv
import numpy as np


@lru_cache(maxsize=112)
def template(d):
    h = max(3, round(d * 0.14))
    w = round(0.43 * d)
    m = np.zeros((3 * h, d + w + 4), np.float32)
    for j in (2, 2 + d):
        m[:h, j : j + w] = 1
        m[h : 2 * h, j : j + w] = -2
        m[2 * h :, j : j + w] = 1
    return m / (4 * h * w)


def follow(g, prev, stationary):
    # Paired contrast, constrained joint translation and scale. A stopped vehicle
    # keeps the original red reference, never follows a moving green highlight.
    x, y, d = prev
    best = None
    for size in range(round(d) - 1, round(d) + 2):
        if not 10 <= size <= 100:
            continue
        kernel = template(size)
        h, w = kernel.shape
        p = round(x - size * 0.06 - 2)
        q = round(y - h / 2)
        dx, dy = (3, 4) if stationary else (7, 10)
        view = g[q - dy : q + h + dy, p - dx : p + w + dx]
        if view.shape != (h + 2 * dy, w + 2 * dx):
            continue
        scores = cv.matchTemplate(view.astype(np.float32), kernel, cv.TM_CCORR)
        yy, xx = np.indices(scores.shape)
        rank = scores - 0.7 * abs(xx - dx) - 0.45 * abs(yy - dy) - abs(size - d) * 1.4
        j, i = np.unravel_index(rank.argmax(), rank.shape)
        xp, yp = p + i - dx, q + j - dy
        if best is None or rank[j, i] > best[0]:
            patch = g[yp : yp + h, xp : xp + w]
            n = h // 3
            dark = []
            for start in (2, 2 + size):
                v = patch[:, start : start + round(0.43 * size)]
                dark.append(
                    0.5 * (v[:n].mean() + v[2 * n :].mean()) - v[n : 2 * n].mean()
                )
            best = (
                rank[j, i],
                min(dark),
                np.array([xp + 2 + size * 0.06, yp + h / 2, size]),
            )
    return best[2] if best and best[1] > 13 and best[0] > 16 else None


def spots(im):
    b, g, r = cv.split(im[20:345, 40:504])
    night = cv.mean(g[:200:6, ::6])[0] < 55
    excess = cv.subtract(r, g)
    mask = cv.bitwise_and(
        cv.compare(excess, 24, cv.CMP_GT),
        cv.compare(cv.subtract(r, cv.addWeighted(g, 0.5, b, 0.5, 0)), 12, cv.CMP_GT),
    )
    if night:
        # Remove bloom and join split ring-shaped red cores.
        mask = cv.bitwise_and(
            cv.compare(r, 190, cv.CMP_GT), cv.compare(excess, 62, cv.CMP_GT)
        )
        mask = cv.morphologyEx(mask, cv.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    pts = []
    for x, y, w, h, n in cv.connectedComponentsWithStats(mask)[2][1:].tolist():
        if not (
            4 <= n <= 310
            and 2 <= min(w, h)
            and max(w, h) <= 22
            and 0.42 <= w / h <= 2.5
            and 12 <= y <= 305
            and 7 <= x < 420
        ):
            continue
        u, v = x + w // 2, y + h // 2
        z = np.s_[y : y + h, x : x + w]
        bright = int(r[z].max())
        if bright < 90:
            continue
        pts.append(
            (
                u,
                v,
                n,
                bright,
                int(excess[z].max()),
                int(g[v - 11 : v - 5, u + 2 : u + 8].mean()),
            )
        )
    pairs = []
    if 2 <= len(pts) <= 60:
        for a, c in combinations(pts, 2):
            (x, y, n, p, e, s), (u, v, m, q, h, j) = sorted((a, c))
            d = u - x
            if not (
                11 <= d <= 118
                and abs(y - v) <= max(3, d * (0.095 if night else 0.065))
                and 98 <= (u + x) / 2 <= 366
            ):
                continue
            if max(n, m) > 6 * min(n, m):
                continue

            def contrast(x, y):
                a = min(34, max(5, int(0.4 * d)))
                return int(g[y - 2 : y + 3, x + 2 : x + a + 1].mean())

            left, right = contrast(x, y), contrast(u, v)
            pairs.append(
                (
                    440 + x,
                    80 + (y + v) / 2,
                    d,
                    min(p, q),
                    min(e, h),
                    min(s - left, j - right),
                    max(left, right),
                    n,
                    m,
                )
            )
    greens = []
    if pairs:
        k = cv.bitwise_and(
            cv.compare(cv.subtract(g, r), 58, cv.CMP_GT),
            cv.compare(cv.subtract(b, g), 32, cv.CMP_LT),
        )
        for x, y, w, h, n in cv.connectedComponentsWithStats(k)[2][1:].tolist():
            if (
                4 <= n <= 380
                and 2 <= min(w, h)
                and max(w, h) <= 26
                and 0.35 <= w / h <= 3
                and g[y : y + h, x : x + w].max() > 110
            ):
                greens.append((440 + x + w // 2, 80 + y + h // 2))
    return night, pairs, greens


def solitary(im):
    b, g, r = cv.split(im[50:337, 40:504])
    hot = cv.bitwise_and(
        cv.compare(r, 190, cv.CMP_GT), cv.compare(cv.subtract(r, g), 75, cv.CMP_GT)
    )
    hot = cv.morphologyEx(hot, cv.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    _, _, stats, _ = cv.connectedComponentsWithStats(hot)
    hits = []
    for x, y, w, h, n in stats[1:].tolist():
        if not (
            3 <= n <= 370
            and 2 <= min(w, h)
            and max(w, h) <= 23
            and 0.42 <= w / h <= 2.4
            and 50 < y < 266
        ):
            continue
        u, v = x + w // 2, y + h // 2
        if not 24 < u < 440:
            continue
        roi = im[50 + y : 50 + y + h, 40 + x : 40 + x + w].astype("int16")
        blue, green, red = roi.transpose(2, 0, 1)
        pure = (
            (red - green > 105)
            & (red - green > 1.6 * (green - blue))
            & (red > 205)
            & (red > blue)
        )
        if pure.sum() < 3:
            continue
        glow = im[50 + v - 12 : 50 + v + 13, 40 + u - 12 : 40 + u + 13].astype("int16")
        b1, g1, r1 = glow.transpose(2, 0, 1)
        hits.append(
            [
                440 + u,
                110 + v,
                w,
                h,
                n,
                int(pure.sum()),
                int((r1 - g1 > 32).sum()),
                int(g1.mean()),
                int(r1.max()),
            ]
        )
    greens = []
    if hits:
        mask = cv.bitwise_and(
            cv.compare(cv.subtract(g, r), 60, cv.CMP_GT),
            cv.compare(cv.subtract(b, g), 30, cv.CMP_LT),
        )
        for x, y, w, h, n in cv.connectedComponentsWithStats(mask)[2][1:].tolist():
            if n >= 4 and max(w, h) <= 33 and 0.3 <= w / h <= 3:
                greens.append([440 + x + w // 2, 50 + y + h // 2])
    return hits, greens


def colour(im, x, y, d):
    # Both lamp centres must be red-dominant. Exclude yellow/amber and warm white highlights.
    counts = []
    for u in (x, x + d):
        w = max(3, min(10, round(0.18 * d)))
        b, g, r = (
            im[round(y) - w : round(y) + w + 1, round(u) - w : round(u) + w + 1]
            .astype(np.int16)
            .transpose(2, 0, 1)
        )
        strong = (r >= 128) & (r - g >= 28) & (r - g > 1.5 * (g - b)) & (r >= b)
        counts.append(int(strong.sum()))
    return min(counts) >= 3


@dataclass(frozen=True)
class Cue:
    x: float
    y: float
    separation: float
    night: bool


def credible(night, p):
    x, y, d, peak, excess, contrast, side, n, m = p
    if not (
        11 <= d <= 92
        and 190 < y < 390
        and 550 < x + d / 2 < 790
        and max(n, m) <= 3.5 * min(n, m)
    ):
        return False
    if night:
        # Separate bright cores and reject very broad tail-light pairs.
        return (
            peak >= 220
            and excess >= 115
            and side < 48
            and y < 376
            and y + d < 395
            and 6 <= min(n, m)
            and max(n, m) < max(24, 0.14 * d * d)
        )
    return (
        peak >= 132 and excess >= max(30, peak - 145) and contrast > 14 and side < 125
    )


class Approach:
    def __init__(self):
        self.samples = deque()
        self.last = None
        self.lock = False

    def clear(self):
        self.samples.clear()
        self.lock = False

    def step(self, t, feature, speed, green=False):
        if self.last is not None and not 0 < t - self.last <= 0.16:
            self.clear()
        self.last = t
        night, pairs, greens = feature
        if green or not isfinite(speed) or speed < 2.0:
            self.clear()
            return
        while self.samples and self.samples[0][0] < t - 1.8:
            self.samples.popleft()
        ps = [p for p in pairs if credible(night, p)]
        if len(ps) > 1:
            self.clear()
            return
        if not ps:
            if self.samples and t - self.samples[-1][0] > 0.21:
                self.lock = False
            return
        x, y, d = ps[0][:3]
        cx = x + d / 2
        if any(abs(u - cx) < max(95, 1.5 * d) and 145 < v < y + 8 for u, v in greens):
            self.clear()
            return
        if self.samples:
            prev, a, b, w, ng = self.samples[-1]
            dt = t - prev
            if (
                ng != night
                or abs(a - cx) > 5 + 13 * dt
                or abs(b - y) > 8 + 20 * dt
                or abs(w - d) > max(3, w * (0.12 + 0.24 * dt))
            ):
                self.clear()
            if dt > 0.21:
                self.lock = False
        self.samples.append((t, cx, y, d, night))
        recent = [s for s in self.samples if s[0] >= t - 0.42]
        if len(recent) < 4 or t - recent[0][0] < 0.14:
            return
        # Previous geometry may support a new measurement but never keeps it on by itself.
        if not self.lock:
            if d > 70 or len(self.samples) < 6:
                return
            prior = [
                s
                for s in self.samples
                if s[0] < t - 0.18 and d - s[3] >= max(2, 0.09 * s[3]) and s[2] - y >= 4
            ]
            if len(prior) < 2:
                return
            self.lock = True
        return Cue(x, y, d, night)


class Dim:
    def __init__(self):
        self.pos = None
        self.last = None
        self.origin = None
        self.recent = deque()

    def reset(self):
        self.pos = None
        self.recent.clear()

    def step(self, t, speed, green, seed, frame):
        if self.last is not None:
            dt = t - self.last
            if not 0 < dt <= 0.32:
                self.reset()
            elif dt > 0.16:
                # Reacquire the two physical housings. Do not reuse colour votes from before the gap.
                self.recent.clear()
        self.last = t
        if green or not isfinite(speed) or speed < 2 or frame is None:
            self.reset()
            return None
        if seed is not None:
            self.origin = t
            self.pos = np.array(seed, dtype=float) - [400, 80, 0]
            self.recent.clear()
            return None
        if self.pos is None:
            return None
        if t - self.origin > 1.8:
            self.reset()
            return None
        p = follow(frame[:, :, 1], self.pos, False)
        if p is None or abs(p[2] - self.pos[2]) > 1.01:
            self.reset()
            return None
        self.pos = p
        x, y, d = p
        if (
            x < 10
            or y < 12
            or y + 12 >= frame.shape[0]
            or x + 1.55 * d + 12 >= frame.shape[1]
        ):
            self.reset()
            return None
        # Require fresh chroma at both tracked leftmost lenses. A dark backplate alone is insufficient.
        values = []
        for u in [x, x + d]:
            w = max(3, min(7, round(d * 0.14)))
            j, k = round(u), round(y)
            b, g, r = (
                frame[k - 10 : k + 11, j - 7 : j + round(0.48 * d) + 6]
                .astype(np.int16)
                .transpose(2, 0, 1)
            )
            if ((g - r > 42) & (g > b - 35) & (g > 95)).sum() >= 3:
                self.reset()
                return None
            h = r - g
            sl = np.s_[10 - w : 11 + w, 7 - w : 8 + w]
            background = np.median(np.concatenate((h[:3, :14], h[-3:, :14])))
            # Weak red can still look blue in haze. Test local contrast and compare red to both channels.
            good = (
                (h[sl] >= 10)
                & (h[sl] >= background + 17)
                & (r[sl] >= 65)
                & (r[sl] - b[sl] >= -20)
                & (h[sl] > 1.5 * (g[sl] - b[sl]))
            )
            values.append(
                (int(good.sum()), int(h[sl][good].max()) if good.any() else 0)
            )
        both = min(a for a, b in values) >= 3
        while self.recent and t - self.recent[0] > 0.28:
            self.recent.popleft()
        if both:
            self.recent.append(t)
        valid = both and max(b for a, b in values) >= 18 and len(self.recent) >= 2
        return (x + 400, y + 80, d, valid, *[v[1] for v in values])


class Single:
    def __init__(self):
        self.tracks = []
        self.time = None

    def step(self, t, speed, green, observations):
        if self.time is not None and not 0 < t - self.time <= 0.16:
            self.tracks = []
        self.time = t
        if green or not isfinite(speed) or speed < 2:
            self.tracks = []
            return []
        lamps, greens = observations
        tracks = [a for a in self.tracks if t - a[-1][0] <= 0.16]
        eligible = []
        for x, y, w, h, n, pure, halo, mean, peak in lamps:
            if not (
                530 < x < 785
                and 183 < y < 357
                and 0.62 <= w / h <= 1.5
                and 4 <= pure
                and mean < 65
                and peak >= 235
                and max(55, 3 * n) <= halo
            ):
                continue
            if any(
                8 < abs(x - a) < 122 and abs(y - b) < max(5, 0.1 * abs(x - a))
                for a, b, *_ in lamps
            ):
                continue
            if any(abs(x - a) < 95 and y - 130 < b < y + 10 for a, b in greens):
                continue
            eligible.append((t, x, y, max(w, h), halo))
        # Match by proximity, refusing ambiguous assignments when two histories cross.
        used = set()
        out = []
        for p in eligible:
            _, x, y, size, halo = p
            near = [
                i
                for i, a in enumerate(tracks)
                if i not in used
                and abs(x - a[-1][1]) < 7
                and abs(y - a[-1][2]) < 10
                and abs(size - a[-1][3]) <= 4
            ]
            if len(near) > 1:
                continue
            if not near:
                tracks.append(deque())
                i = len(tracks) - 1
            else:
                i = near[0]
            used.add(i)
            a = tracks[i]
            a.append(p)
            while t - a[0][0] > 1.35:
                a.popleft()
            if len(a) < 7 or t - a[0][0] < 0.45:
                continue
            old = np.median(list(a)[:3], axis=0)
            cur = np.median(list(a)[-3:], axis=0)
            if (
                cur[2] < old[2] - 9
                and cur[3] >= old[3] + 1
                and cur[4] > old[4] * 1.28
                and abs(cur[1] - old[1]) < 27
            ):
                out.append((x, y, size))
        self.tracks = tracks
        return out if len(out) == 1 else []


@dataclass(frozen=True)
class Reading:
    x: float
    y: float
    spacing: float
    single: bool = False


def contrary(frame, p, single):
    x, y, d = p
    if not (5 < x < frame.shape[1] - 5 and 6 < y < frame.shape[0] - 6):
        return True
    margin = max(5, round(d * 0.18))
    pale = 0
    for u in [x] if single else [x, x + d]:
        w = round(0.55 * d) if not single else max(15, round(d * 2))
        roi = frame[
            max(0, round(y) - margin) : round(y) + margin + 1,
            max(0, round(u) - margin) : round(u) + w + margin,
        ]
        if not roi.size:
            return True
        b, g, r = roi.astype(np.int16).transpose(2, 0, 1)
        # Either colour invalidates borrowed evidence. Neither can approve travel.
        if ((g - r > 40) & (b < g + 42) & (g >= 92)).sum() >= 3:
            return True
        # Symmetric, weak green in both housings is a conflict, never a departure request.
        if ((g - r >= 16) & (g >= b + 5) & (g >= 75)).sum() >= 3:
            pale += 1
        # Bright red lamps at night can have a few clipped, warm edge pixels.
        warm = (
            (r >= 150)
            & (g > 100)
            & (g - b > 55)
            & (r - g >= 0)
            & (r - g < 1.35 * (g - b))
        ).sum()
        red = ((r >= 150) & (r - g > 100) & (r > b)).sum()
        if warm >= 4 and warm * 4 >= red:
            return True
    return pale == 2


class StopMemory:
    """Remember a joint observation while the same fixture is visible. Never refresh on geometry."""

    def __init__(self, limit=3.5, blind=0.30):
        self.limit = limit
        self.blind = blind
        self.last = None
        self.previous = None
        self.changed = None
        self.clear("init")

    def clear(self, reason):
        self.point = None
        self.reason = reason
        self.seen = self.red = None
        self.single = False
        return False

    def step(self, t, speed, allowed, stop, green, obs, frame):
        gap = self.last is not None and not 0 < t - self.last <= self.blind
        self.last = t
        if gap:
            self.previous = None
            self.clear("clock")
        if not allowed or not isfinite(speed) or speed < 2.0:
            return self.clear("handover")
        if green:
            return self.clear("green")
        if frame is not None:
            # A genuinely stationary camera can repeat crops. Only applied to moving records.
            if self.previous is None or not np.array_equal(frame, self.previous):
                self.previous = frame.copy()
                self.changed = t
            elif t - self.changed > self.blind:
                return self.clear("frozen")
            else:
                frame = None
                obs = None
        if frame is not None and (self.point is not None or obs is not None):
            sample = frame[::12, ::12]
            if np.array_equal(sample[:, :, 0], sample[:, :, 1]) and np.array_equal(
                sample[:, :, 1], sample[:, :, 2]
            ):
                return self.clear("colour-lost")
        if frame is None and obs is not None:
            raise ValueError("No new evidence without image")
        if self.point is not None and t - self.red > self.limit:
            self.clear("age")
        if self.point is not None and t - self.seen > self.blind:
            self.clear("no-image")
        if obs is not None:
            pos = np.array([obs.x - 400, obs.y - 80, obs.spacing])
            if self.point is not None and (
                self.single != obs.single or np.any(abs(pos - self.point) > [13, 14, 8])
            ):
                self.clear("target-change")
            if contrary(frame, pos, obs.single):
                return self.clear("conflict")
            if stop:
                self.red = self.seen = t
                self.single = obs.single
                self.point = pos
                self.reason = "joint"
                return True
        if self.point is None:
            return False
        if frame is not None:
            if contrary(frame, self.point, self.single):
                return self.clear("conflict")
            # Only paired housings provide structural continuity beyond the brief missing-frame budget.
            if not self.single:
                pos = follow(frame[:, :, 1], self.point, False)
                if pos is not None:
                    if contrary(frame, pos, False):
                        return self.clear("conflict")
                    self.point = pos
                    self.seen = t
                    self.reason = "visible"
                    return True
        self.reason = "gap"
        return True


class Geometry(Approach):
    def step(self, t, feature, speed, green=False):
        # Short loss: only retain past geometry, require the ordinary reacquisition test.
        if self.last is not None and 0.16 < t - self.last <= 0.22:
            self.last = None
            self.lock = False
        return super().step(t, feature, speed, green)


def lens_pair(im, pos):
    """Refine lamp centres independently of the contrast template on the backing."""
    x, y, d = pos
    if not 14 <= d <= 45 or contrary(im, pos, False):
        return
    cy = round(y)
    lamps = []
    for cx in (round(x), round(x + d)):
        roi = im[cy - 10 : cy + 11, cx - 7 : cx + 8]
        if roi.shape != (21, 15, 3):
            return
        b, g, r = roi.astype(np.int16).transpose(2, 0, 1)
        h = r - g
        bg = np.median(np.r_[h[:3].ravel(), h[-3:].ravel()])
        mask = (
            (h >= 10)
            & (h >= bg + 17)
            & (r >= 65)
            & (r - b >= -20)
            & (h > 1.5 * (g - b))
        )
        # Bound the search to the left lens, excluding the centre/arrow slots.
        mask[:5] = mask[16:] = False
        mask[:, :2] = mask[:, 11:] = False
        n, labels, stats, centers = cv.connectedComponentsWithStats(
            mask.astype(np.uint8)
        )
        selected = [j for j in range(1, n) if stats[j, 4] >= 3]
        if len(selected) != 1:
            return
        j = selected[0]
        if stats[j, 4] > 32 or max(stats[j, 2:4]) > 7:
            return
        lamps.append((*list(centers[j] - [7, 10]), h[labels == j].max()))
    a, b = lamps
    if (
        abs(a[0] - b[0]) > min(5, 0.30 * d)
        or abs(a[1] - b[1]) > 2.5
        or max(a[2], b[2]) < 18
    ):
        return
    return np.array([a[:2], b[:2]])


class FreshPair:
    def __init__(self):
        self.approach = Geometry()
        self.dim = Dim()
        self.last_lamps = None

    def step(self, t, v, green, feature, im):
        c = self.approach.step(t, feature, v, green)
        seed = (
            (c.x, c.y, c.separation)
            if c and colour(im, c.x - 400, c.y - 80, c.separation)
            else None
        )
        d = self.dim.step(t, v, green, seed, im)
        previous = self.last_lamps
        self.last_lamps = None
        if seed:
            return Reading(*seed)
        if not d:
            return
        p = lens_pair(im, self.dim.pos)
        if p is not None:
            self.last_lamps = (t, p)
            if (
                previous
                and 0 < t - previous[0] <= 0.11
                and np.max(abs(p - previous[1])) <= 2.5
            ):
                return Reading(*d[:3])
        if d[3]:
            return Reading(*d[:3])


class Gaps:
    def __init__(self):
        self.mon = StopMemory()
        self.last_image = None
        self.paused = False

    def step(self, t, v, ok, plan, green, z, image):
        m = self.mon
        if (
            self.last_image is not None
            and t - self.last_image > 0.14
            and image is None
            and plan
        ):
            self.paused = True
        if self.paused and ((not plan and image is None) or t - self.last_image > 0.22):
            self.paused = False
            m.clear("not-revalidated")
        if image is not None:
            self.last_image = t
        active = m.step(t, v, ok, plan, green, z, image)
        if self.paused:
            if image is None:
                return False, "base-only"
            self.paused = False
            if m.reason not in ("joint", "visible"):
                active = m.clear("lost-housing")
        return active, m.reason
