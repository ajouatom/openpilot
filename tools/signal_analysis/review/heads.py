"""Separate lens illumination from arrow shape and stationary lead lamp evidence."""

from collections import deque
from dataclasses import dataclass
from functools import lru_cache
from itertools import combinations

import cv2 as cv
import numpy as np

from openpilot.selfdrive.carrot.signal_start_guard import SignalStartGuard as Guard


def redmask(im):
    b, g, r = im.astype(np.int16).transpose(2, 0, 1)
    return (r - g > 52) & (r > 135) & (r - b > 28)


def confirm(im, box):
    x, y, u, v = box
    w = u - x
    h = v - y
    if not (13 <= w <= 75 and 5 <= h <= 35 and 1.6 <= w / h <= 5.5):
        return False
    rgb = im[max(y - 62, 0) : v - 58, max(x - 402, 0) : u - 398]
    if not rgb.size:
        return False
    b, g, r = rgb.astype(np.int16).transpose(2, 0, 1)
    if redmask(rgb).sum() >= 3:
        return False
    cyan = (g - r > 65) & (g > 105) & (b - g < 42) & (g >= b - 36)
    # The far-right lens, not a green mark in the arrow slot.
    return cyan[:, 2 + int(0.81 * w) :].sum() >= 4


def near(a, b):
    x, y, u, v = a
    p, q, s, t = b
    w = u - x
    h = v - y
    return (
        abs((y + v - q - t) * 0.5) < max(3, h * 0.42)
        and 0.42 * w <= s - p <= 1.55 * w
        and x - 0.4 * w <= p <= x + 0.5 * w
        and x + 0.67 * w <= s <= u + 0.44 * w
    )


def blobs(mask):
    return [
        (x + 400, y + 60, w, h, n)
        for x, y, w, h, n in cv.connectedComponentsWithStats(mask.astype("uint8"))[2][
            1:
        ].tolist()
        if n >= 4
    ]


def pair_of_red(mask, box):
    x, y, u, v = box
    w = u - x
    if not (15 <= w <= 64 and v < 350):
        return
    lights = [
        (i + a / 2, j + b / 2, n)
        for i, j, a, b, n in blobs(mask)
        if 480 < i < 850
        and abs(j + b / 2 - (y + v) / 2) <= max(6, w * 0.32)
        and 0.58 <= a / b <= 1.65
        and min(a, b) >= 3
        and max(a, b) <= 0.6 * w
        and n >= 8
    ]
    choices = []
    for (i, j, n), (k, l, m) in combinations(sorted(lights), 2):
        if (
            not 1.9 * w <= k - i <= 4.6 * w
            or abs(l - j) > max(4, 0.10 * (k - i))
            or max(m, n) > 2.7 * min(m, n)
        ):
            continue
        if min(abs(x - i), abs(x - k)) > 0.39 * w or abs((i + k + w) / 2 - 672) > 100:
            continue
        choices.append(np.array([[i, j], [k, l]]))
    if len(choices) == 1:
        return choices[0]


def far_lenses(im, pair, w):
    if pair is None:
        return False
    for x, y in pair:
        r = max(3, round(0.23 * w))
        p = round(x) - 400
        q = round(y) - 60
        roi = im[q - r : q + r + 1, p - r : p + round(w) + r]
        if roi.shape[0] != 2 * r + 1 or redmask(roi).sum() >= 3:
            return False
        b, g, red = roi.astype(np.int16).transpose(2, 0, 1)
        green = (g - red > 65) & (g > 105) & (b - g < 42)
        if green[:, r + round(0.70 * w) : r + round(1.07 * w)].sum() < 4:
            return False
    return True


def tail_pattern(red, ctx):
    """Brake bar centred over a matched lower pair, corroborated with a stationary lead."""
    if not (
        ctx.radar_ok == True
        and ctx.lead == True
        and 1 < ctx.distance < 12
        and abs(ctx.relative) < 0.7
    ):
        return False
    lights = [
        (x + w / 2, y + h / 2, w, h)
        for x, y, w, h, n in blobs(red)
        if n >= 60 and w >= 12 and y >= 255
    ]
    for (x, y, w, h), (u, v, a, b) in combinations(sorted(lights), 2):
        if not (
            115 < u - x < 470
            and abs(y - v) < 0.12 * (u - x)
            and 0.45 < w / a < 2.2
            and abs((u + x) / 2 - 672) < 85
        ):
            continue
        if any(
            abs(p - (u + x) / 2) < 0.14 * (u - x)
            and 0.16 * (u - x) < y - q < 0.68 * (u - x)
            and s >= 3 * t
            and s > 0.12 * (u - x)
            for p, q, s, t in lights
        ):
            return True
    return False


def category(box, anchor, tail):
    x, y, u, v = box
    if tail and y >= 350 and u - x > 100 and abs((x + u) / 2 - 672) < 90:
        return "lead-tail-pattern"
    if anchor is None:
        return "unknown"
    offset = (y + v - anchor[1] - anchor[3]) / 2
    if abs(offset) < max(15, anchor[3] - anchor[1]):
        return "same-row-unknown"
    if offset > 45:
        return "lower-unknown"
    return "other-unknown"


class Pair:
    def __init__(self):
        self.red = deque()
        self.fixed = None
        self.last = None
        self.since = None
        self.box = None
        self.red_stamp = None
        self.support = 0.0
        self.streak = 0
        self.interrupted = False

    def observe(self, t, anchor, image, colour, tracks, ctx):
        if (
            anchor is None
            or anchor != self.box
            or self.last is not None
            and not 0 < t - self.last <= 0.22
        ):
            self.__init__()
        self.box = anchor
        dt = t - self.last if self.last is not None else 0.0
        self.last = t
        reds = redmask(image)
        tail = tail_pattern(reds, ctx)
        kinds = sorted(
            set(category(q["box"], anchor, tail) for q in tracks if q["raw"] == "red")
        )
        if anchor is None:
            return False, tail, kinds
        pair = pair_of_red(reds, anchor)
        while self.red and t - self.red[0][0] > 0.85:
            self.red.popleft()
        if pair is not None:
            if self.red and abs(self.red[-1][1] - pair).max() > 4:
                self.red.clear()
                self.fixed = None
            self.red.append((t, pair))
            if len(self.red) >= 5 and t - self.red[0][0] >= 0.35:
                self.fixed = np.median([x for _, x in self.red], axis=0)
                self.red_stamp = t
        if self.fixed is not None and t - self.red_stamp > 2.2:
            self.fixed = None
        if not (colour and far_lenses(image, self.fixed, anchor[2] - anchor[0])):
            self.since = None
            self.streak = 0
            self.support = 0.0
            self.interrupted = False
            return False, tail, kinds
        # Count only intervals with observed green at both ends. A single short gap
        # can preserve the previous measurement, never add time or create a vote.
        if self.since is None or dt > 0.16 and self.interrupted:
            self.support = 0.0
            self.since = t
            self.interrupted = False
            self.streak = 1
        elif dt > 0.16:
            self.interrupted = True
            self.streak = 1
        else:
            self.streak += 1
            self.support += dt
        return self.streak >= 3 and self.support >= 0.7, tail, kinds


def secondary(m, t, box, image, entries):
    if (
        box is None
        or m.fixed is None
        or m.box != box
        or m.red_stamp is None
        or not 0 < t - m.red_stamp <= 2.2
    ):
        return False
    if not confirm(image, box) or not far_lenses(image, m.fixed, box[2] - box[0]):
        return False
    shift = []
    for x, y in m.fixed:
        shift.append((x - box[0], y - (box[1] + box[3]) / 2))
    shift.sort(key=lambda p: abs(p[0]))
    (x, y), (u, v) = shift
    other = [round(val + off) for val, off in zip(box, [u - x, v - y, u - x, v - y])]

    # An aged/unknown primary cannot certify its own transition. Require a current
    # positive detector on the other housing, simultaneous fresh light on both,
    # and reject all red boxes intersecting either housing.
    def intersects(a, b):
        return min(a[2], b[2]) > max(a[0], b[0]) and min(a[3], b[3]) > max(a[1], b[1])

    if any(
        e["raw"] == "red" and (intersects(e["box"], box) or intersects(e["box"], other))
        for e in entries
    ):
        return False
    return bool(
        confirm(image, other)
        and any(
            e["raw"] == "green" and Guard.front(e["box"]) and near(other, e["box"])
            for e in entries
        )
    )


@dataclass(frozen=True)
class Shape:
    label: str
    reason: str
    score: float = 0
    margin: float = 0
    clipped: float = 0
    diameter: float = 0


@lru_cache(None)
def templates(d):
    # Antialias ideal arrows and circles, modelling blur and a small amount of misalignment.
    values = []
    size = d * 2 + 5
    for i in range(3):
        for scale in (0.84, 1.0, 1.12):
            for width in (0.16, 0.23):
                y, x = np.mgrid[: size * 4, : size * 4].astype("float32")
                x = (x + 0.5 - size * 2) / (4 * d * scale)
                y = (y + 0.5 - size * 2) / (4 * d * scale)
                if i == 0:
                    outside = x * x + y * y < 0.215
                else:
                    if i == 2:
                        x = -x
                    chevron = (abs(x + 0.39 - abs(y)) < width * 0.68) & (abs(y) < 0.43)
                    shaft = (abs(y) < width * 0.55) & (x > -0.36) & (x < 0.44)
                    outside = chevron | shaft
                s = cv.resize(
                    outside.astype("float32"), (size, size), interpolation=cv.INTER_AREA
                )
                values.append(cv.GaussianBlur(s, (0, 0), max(0.7, d * 0.075)))
    return values


def classify(patch_bgr, diameter):
    d = round(diameter)
    roi = patch_bgr
    if not 9 <= d <= 40:
        return Shape("unknown", "resolution", diameter=d)
    if roi.ndim != 3 or min(roi.shape[:2]) < d + 2 or roi.shape[2] != 3:
        return Shape("unknown", "partial", diameter=d)
    center = np.array(roi.shape[:2]) // 2
    side = d // 2 + 1
    y, x = center
    crop = roi[y - side : y + side + 1, x - side : x + side + 1]
    if crop.shape[:2] != (2 * side + 1, 2 * side + 1):
        return Shape("unknown", "partial", diameter=d)
    b, g, r = crop.astype("float32").transpose(2, 0, 1)
    yy, xx = np.mgrid[-side : side + 1, -side : side + 1]
    core = (xx**2 + yy**2) <= (d * 0.48) ** 2
    clip = float((g[core] >= 250).mean())
    if clip > 0.19 or ((g[core] >= 245) & (r[core] > 180)).sum() > 0.10 * core.sum():
        return Shape("unknown", "glare", clipped=clip, diameter=d)
    # Suppress bright neutral sky/background, while preserving weak dark-on-dark LEDs.
    z = (g - r) * 0.28 + g * 0.72
    if (g[core] - r[core] > 20).sum() < 0.11 * d * d or np.percentile(
        z[core], 94
    ) - np.percentile(z[core], 10) < 20:
        return Shape("unknown", "faint", clipped=clip, diameter=d)
    if (r[core] - g[core] > 28).sum() > 1:
        return Shape("unknown", "red-overlap", clipped=clip, diameter=d)
    scores = []
    for a in templates(d):
        k = a.shape[0] // 2
        border = 1
        s = a[
            k - side - border : k + side + border + 1,
            k - side - border : k + side + border + 1,
        ]
        scores.append(cv.matchTemplate(s, z, cv.TM_CCOEFF_NORMED).max())
    score = np.reshape(scores, (3, -1)).max(axis=1)
    i = int(np.argmax(score))
    best = float(score[i])
    margin = best - float(sorted(score)[-2])
    good = best >= 0.85 and margin >= 0.05
    return Shape(
        ("round", "left", "right")[i] if good else "unknown",
        "shape" if good else "ambiguous",
        best,
        margin,
        clip,
        d,
    )


def at(image, x, y, diameter):
    r = round(diameter) // 2 + 2
    if x - r < 0 or x + r >= image.shape[1] or y - r < 0 or y + r >= image.shape[0]:
        return Shape("unknown", "partial", diameter=diameter)
    return classify(image[y - r : y + r + 1, x - r : x + r + 1], diameter)


@dataclass(frozen=True)
class Readout:
    red: bool = False
    inner: bool = False
    outer: bool = False
    arrow: str = "unknown"
    circle: str = "unknown"
    reason: str = "unknown"


def read(im, point):
    # Point = measured centre of the red lens and apparent housing width.
    x, y, w = point
    x, y = round(x) - 400, round(y) - 60
    if (
        not 18 <= w <= 74
        or x < w * 0.25
        or y < 0.3 * w
        or y + 0.3 * w >= im.shape[0]
        or x + 1.1 * w >= im.shape[1]
    ):
        return Readout()
    radius = max(3, round(w * 0.14))
    a = im[y - radius : y + radius + 1, x - radius : x + round(w) + 1]
    b, g, r = a.astype(np.int16).transpose(2, 0, 1)
    red = ((r - g > 42) & (r - b > 25) & (r > 112))[:, : radius * 2 + 1].sum() >= 3
    # Require local chroma and contrast. Do not assign light in a neighbouring slot to an arrow.
    bg = np.median((g - r)[:, radius + round(0.1 * w) : radius + round(0.32 * w)])
    hot = (g - r > max(28, bg + 22)) & (g > 42) & (g >= b - 36)
    xx = np.arange(a.shape[1]) - radius
    active = []
    for mid in (0.46, 0.74):
        region = abs(xx - mid * w) <= 0.105 * w
        core = (abs(xx - mid * w) <= 0.075 * w)[None, :] & (
            abs(np.arange(len(g))[:, None] - radius) <= max(1, round(w * 0.072))
        )
        on = hot[:, region]
        active.append(
            bool(
                np.count_nonzero(hot & core) >= max(3, 0.15 * core.sum())
                and on.sum() >= max(4, 0.004 * w * w)
                and np.count_nonzero(on.any(axis=0)) >= 2
            )
        )
    # Shape is measured from the current frame; a green slot is not a proven direction.
    labels = []
    why = []
    for mid, lit in zip((0.46, 0.74), active):
        if not lit:
            labels.append("unknown")
            why.append("unlit")
            continue
        area = hot & (abs(xx - mid * w) <= 0.14 * w)
        uy, ux = np.where(area)
        j = x + int(round(float(np.mean(ux)))) - radius
        k = y + int(round(float(np.mean(uy)))) - radius
        obj = at(im, j, k, round(0.175 * w))
        labels.append(obj.label)
        why.append(obj.reason)
    return Readout(
        bool(red),
        *active,
        labels[0] if labels[0] in ("left", "right") else "unknown",
        labels[1] if labels[1] == "round" else "unknown",
        "/".join(why),
    )


def red_sources(im, tracks):
    # Associate only with raw red evidence, never pick a head on green.
    out = []
    for q in tracks:
        if q["raw"] != "red":
            continue
        x, y, u, v = q["box"]
        w = u - x
        h = v - y
        if not (
            470 <= x <= 838 and 100 <= y <= 335 and 18 <= w <= 74 and 1.65 <= w / h <= 5
        ):
            continue
        j = x - 400
        k = round((y + v) / 2) - 60
        crop = im[k - h : k + h + 1, j - round(0.24 * w) : j + round(0.41 * w)]
        if crop.size == 0:
            continue
        b, g, r = crop.astype(np.int16).transpose(2, 0, 1)
        mask = ((r - g > 45) & (r - b > 25) & (r > 115)).astype(np.uint8)
        n, _, s, c = cv.connectedComponentsWithStats(mask)
        good = [
            i for i in range(1, n) if s[i, 4] >= 6 and 0.5 <= s[i, 2] / s[i, 3] <= 1.85
        ]
        if len(good) != 1:
            continue
        cx, cy = c[good[0]]
        if abs(cy - h) > 0.55 * h:
            continue
        out.append(np.array([x - round(0.24 * w) + cx, k + 60 - h + cy, w]))
    return out


class Heads:
    def __init__(self):
        self.history = deque()
        self.fixed = []
        self.last = None

    def step(self, t, frame, tracks, stationary):
        if not stationary or self.last is not None and not 0 < t - self.last <= 0.22:
            self.__init__()
        if not stationary:
            return []
        self.last = t
        pts = red_sources(frame, tracks)
        self.history.append((t, pts))
        while self.history and t - self.history[0][0] > 0.8:
            self.history.popleft()
        self.fixed = [(s, p) for s, p in self.fixed if t - s <= 2.2]
        for p in pts:
            near = lambda x: np.all(abs(x - p) <= [4, 4, max(4, p[2] * 0.19)])
            stable = [
                (s, z[0])
                for s, boxes in self.history
                if len(z := [x for x in boxes if near(x)]) == 1
            ]
            if len(stable) < 6 or t - stable[0][0] < 0.35:
                continue
            cand = np.median([x for _, x in stable], axis=0)
            self.fixed = [(s, x) for s, x in self.fixed if not near(x)]
            self.fixed.append((t, cand))
        return [(p, read(frame, p)) for _, p in self.fixed]
