"""Extra colour evidence on the unencoded image. For matched-frame log review only."""

import cv2 as cv
import numpy as np

from .approach import contrary, follow


def _measure(image, point):
    x, y, d = point
    if not 14 <= d <= 45:
        return
    centers = []
    for u in [x, x + d]:
        j, k = round(u), round(y)
        # Do not search the other lens slots. Estimate the colour cast above and below.
        patch = image[k - 10 : k + 11, j - 8 : j + 7]
        if patch.shape != (21, 15, 3):
            return
        b, g, r = patch.astype(np.float32).transpose(2, 0, 1)
        h = r - g
        z = r - b
        ring = np.r_[0:4, 17:21]
        bias = np.median(h[ring])
        blue_bias = np.median(z[ring])
        valid = (
            (h >= 10)
            & (h - bias >= 19)
            & (z - blue_bias >= 12)
            & (z >= -22)
            & (r >= 64)
            & (h > 1.5 * (g - b))
        )
        valid[:5] = valid[16:] = False
        valid[:, :2] = valid[:, 12:] = False
        n, labels, stats, c = cv.connectedComponentsWithStats(valid.astype(np.uint8))
        parts = [i for i in range(1, n) if stats[i, 4] >= 3]
        if len(parts) != 1:
            return
        p = parts[0]
        if stats[p, 4] > 34 or max(stats[p, 2:4]) > 7:
            return
        centers.append(
            [
                *list(c[p] - [8, 10]),
                h[labels == p].max(),
                (h[labels == p] - bias).mean(),
            ]
        )
    a, b = centers
    if (
        abs(a[0] - b[0]) > min(5, 0.30 * d)
        or abs(a[1] - b[1]) > 2.5
        or (max(a[2], b[2]) < 15 and min(a[3], b[3]) < 25)
    ):
        return
    return np.array(centers)[:, :2]


def warmup():
    """Resolve lazy NumPy and OpenCV work before the first camera acknowledgement."""
    fixture = np.full((64, 96, 3), 160, np.uint8)
    for x in (25, 45):
        fixture[30:34, x - 1 : x + 8] = [46, 44, 32]
        fixture[30:33, x : x + 2] = [90, 72, 114]
    _measure(fixture, (25, 32, 20))
    follow(fixture[:, :, 1], (25, 32, 20), False)


class Recheck:
    def __init__(self):
        self.last = self.anchor = self.renewed = -100.0
        self.pos = self.offsets = self.image = None
        self.pending = False

    def step(self, t, image, source, reason, point, green):
        if not 0 < t - self.last <= 0.16:
            self.__init__()
        if (
            green
            or image is None
            or not np.isfinite(t)
            or reason
            in (
                "conflict",
                "clock",
                "target-change",
                "ineligible",
                "colour-lost",
                "green",
                "frozen",
                "no-image",
            )
            or source == "single"
        ):
            self.__init__()
            return False
        if source == "paired" and point is not None:
            self.anchor = self.renewed = t
            self.pos = np.array(point, dtype=float)
        elif (
            self.pos is not None
            and t - self.anchor <= 2.4
            and (t - self.anchor <= 1.8 or t - self.renewed <= 0.16)
        ):
            self.pos = follow(image[:, :, 1], self.pos, False)
        else:
            self.__init__()
            return False
        if (
            self.pos is None
            or (self.image is not None and np.array_equal(image, self.image))
            or contrary(image, self.pos, False)
            or (point is not None and np.any(abs(self.pos - point) > [5, 5, 4]))
        ):
            self.__init__()
            return False
        offsets = _measure(image, self.pos)
        candidate = bool(
            source == "none"
            and offsets is not None
            and self.offsets is not None
            and t - self.last <= 0.13
            and np.max(abs(offsets - self.offsets)) <= 3.25
        )
        seen = self.pending and candidate
        if seen:
            self.renewed = t
        self.pending = candidate
        self.last = t
        self.offsets = offsets
        self.image = image.copy()
        return seen
