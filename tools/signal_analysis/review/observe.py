"""Forward-camera diagnostics. No path from these measurements to control or UI topics."""

from collections import deque
from types import SimpleNamespace as NS

import numpy as np

from .approach import FreshPair, Gaps, Reading, Single, solitary, spots
from .heads import Guard, Heads, Pair, confirm, near, redmask, secondary
from .lane import Association, Corridor
from .recheck import Recheck


class ApproachReview:
    def __init__(self):
        self.pair = FreshPair()
        self.single = Single()
        self.memory = Gaps()
        self.recheck = Recheck()

    def step(self, t, speed, plan, green, tracks, image):
        # Preserve only bounded memory on short gaps. Never insert colour votes.
        if image is None:
            self.recheck = Recheck()
            active, reason = self.memory.step(t, speed, True, plan, green, None, None)
            return dict(source="none", memory=active, reason=reason)
        feature = spots(image)
        crop = image[20:360, :530]
        obs = self.pair.step(t, speed, green, feature, crop)
        solo = self.single.step(
            t, speed, green, solitary(image) if feature[0] else ([], [])
        )
        source = "none"
        if obs:
            source = "paired" if self.pair.dim.origin == t else "faint"
        elif solo:
            u, v, size = solo[0]
            colors = {
                q["raw"]
                for q in tracks
                for x, y, r, b in [q["box"]]
                if x - 4 <= u <= r + 4 and y - 4 <= v <= b + 4
            }
            if "red" in colors and "green" not in colors:
                obs = Reading(u, v, size, True)
                source = "single"
        active, reason = self.memory.step(t, speed, True, plan, green, obs, crop)
        point = self.memory.mon.point
        if point is None and source in ("paired", "faint"):
            point = self.pair.dim.pos
        extra = self.recheck.step(t, crop, source, reason, point, green)
        return dict(source=source, memory=active, reason=reason, extra_red=extra)


class AtRest:
    def __init__(self):
        self.anchor = None
        self.red = deque(maxlen=32)
        self.fixture = Pair()
        self.heads = Heads()
        self.lane = Corridor()
        self.match = Association()
        self.last = None

    def locate(self, t, reds, image):
        if self.anchor is not None:
            return
        candidates = [
            q["box"]
            for q in reds
            if 585 <= (q["box"][0] + q["box"][2]) / 2 <= 750 and q["box"][3] <= 390
        ]
        if not candidates:
            return
        box = min(candidates, key=lambda b: abs(b[0] + b[2] - 1344))
        if self.red and (
            not Guard.matches(self.red[-1][1], box) or t - self.red[-1][0] > 0.16
        ):
            self.red.clear()
        self.red.append((t, box))
        if len(self.red) >= 5 and t - self.red[0][0] >= 0.3:
            candidate = (
                np.median([b for _, b in self.red], axis=0).round().astype(int).tolist()
            )
            x, y, u, v = candidate
            if (
                x >= 402
                and y >= 62
                and redmask(
                    image[y - 62 : v - 58, x - 402 : x - 400 + max(5, (u - x) // 3)]
                ).sum()
                >= 3
            ):
                self.anchor = candidate
            else:
                self.red.clear()

    def step(self, t, tracks, image, ctx, projection):
        if self.last is not None and not 0 < t - self.last <= 0.22:
            self.__init__()
        self.last = t
        tracks = [q for q in tracks if Guard.front(q["box"])]
        reds = [q for q in tracks if q["raw"] == "red"]
        self.locate(t, reds, image)
        box = self.anchor
        lane, method = self.lane.observe(
            projection, ctx, True, image, self.fixture.fixed
        )
        matched = [
            q for q in tracks if box and q["raw"] == "green" and near(box, q["box"])
        ]
        colour = bool(
            matched
            and not any(near(box, q["box"]) for q in reds)
            and confirm(image, box)
        )
        other = not colour and secondary(self.fixture, t, box, image, tracks)
        paired, tail, kinds = self.fixture.observe(
            t, box, image, colour or other, tracks, ctx
        )
        chosen = self.match.observe(
            t, self.fixture.fixed, box, lane, self.fixture.red_stamp
        )
        lamps = self.heads.step(t, image, tracks, True)
        # Independent channels, potentially on different fixtures. Never merge to infer right of way.
        return dict(
            paired=bool(paired),
            secondary=bool(other),
            aligned=bool(chosen and paired),
            lane=method,
            red_conflict=bool(reds),
            tail=bool(tail),
            red_groups=kinds,
            round=any(h.circle == "round" and not h.red for _, h in lamps),
            arrow=any(h.arrow == "left" for _, h in lamps),
            inner=any(h.inner for _, h in lamps),
            outer=any(h.outer and not h.red for _, h in lamps),
        )


class Review:
    def __init__(self):
        self.approach = self.at_rest = None
        self.last = None

    def step(self, t, image, tracks, c, projection=None):
        if not c.eligible or not np.isfinite([c.speed, t]).all():
            self.__init__()
            return {}
        if self.last is not None and not 0 < t - self.last <= 0.22:
            self.__init__()
        self.last = t
        if c.speed >= 2:
            self.at_rest = None
            if self.approach is None:
                self.approach = ApproachReview()
            return self.approach.step(t, c.speed, c.plan, c.green, tracks, image)
        self.approach = None
        if abs(c.speed) < 0.1:
            if self.at_rest is None:
                self.at_rest = AtRest()
            if image is not None:
                if projection is None:
                    projection = NS(t=t, valid=False)
                return self.at_rest.step(t, tracks, image, c, projection)
        else:
            self.at_rest = None
        return {}
