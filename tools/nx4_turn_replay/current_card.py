"""DisplayTurns and display route tracker from the integrated card sources."""

from dataclasses import dataclass
import math

from replay import FF, S, a9, bits, fresh


@dataclass
class Point:
    target: float
    first_seen: int
    last_seen: int
    last_offset: int
    side: int
    city: bool
    passed: bool = False


@dataclass
class Candidate:
    stamp: int
    last_seen: int
    remaining: float
    last_offset: int
    side: int
    city: bool
    connectable: bool

    @property
    def identity(self):
        return self.stamp, self.side


class RouteTracker:
    def __init__(self):
        self.status = "idle"
        self.epoch = 0
        self.invalid = None

    def expire(self, now):
        if self.status == "recalculating" and now - self.epoch >= 10 * S:
            self.status, self.epoch = "idle", 0

    def update(self, packets, now, valid):
        if valid:
            invalid, self.invalid = self.invalid, None
        else:
            self.invalid = (self.invalid[0] if self.invalid else now, now)
            invalid = self.invalid
        deadline = None
        if invalid and now >= invalid[0] + 3 * S:
            self.status, self.epoch = "idle", 0
            if not valid:
                return
            deadline = max(invalid[0] + 3 * S, invalid[1] + 1)
        for t, frames in packets:
            if deadline is not None and t < deadline:
                continue
            for address, raw in frames:
                if address == 0x4B9 and raw != FF:
                    self.expire(t)
                    state = raw >> 22 & 3
                    if state == 1 and self.status != "active":
                        self.status, self.epoch = "active", t
                    elif state in (0, 2) and self.status == "active":
                        self.status, self.epoch = "recalculating", t
        self.expire(now)


def window(city, offset):
    return max(15, .06 * offset) if city else 15


class DisplayTurns:
    def __init__(self):
        self.tick = None
        self.odometer = 0
        self.selection = None
        self.road = None
        self.position = None
        self.waiting_for_selection = False
        self.interrupted_path = None
        self.invalid_stub = None
        self.passed_at = None
        self.points = []
        self.events = []

    def clear(self, now, why):
        for point in self.points:
            self.log(now, why, point)
        self.points.clear()

    def log(self, now, why, point):
        self.events.append((now, why, point, point.target - self.odometer))

    def reset_selection(self, now, why):
        self.selection = None
        self.clear(now, why)
        self.invalid_stub = self.passed_at = None

    def live(self, now):
        return self.road and fresh(now, self.road[1], S) and fresh(now, self.position, S)

    def expire(self, now):
        if not self.live(now):
            self.clear(now, "road_or_position_stale")
            self.interrupted_path = None
        if self.invalid_stub is not None and now - self.invalid_stub >= 2 * S:
            self.invalid_stub = None
            self.clear(now, "bit3_grace_elapsed")
        if self.selection:
            path, _, stamp = self.selection
            if now - stamp > 45 * S:
                if any(not point.passed for point in self.points):
                    self.interrupted_path = path
                self.reset_selection(now, "selection_45s")
            elif stamp > now:
                self.interrupted_path = None
                self.reset_selection(now, "future_4b9")

    def consume(self, address, raw, now):
        if raw == FF:
            return
        offset, path = bits(raw)
        if address == 0x4A3:
            self.road = raw & 7, now
        elif address == 0x4B4:
            self.position = now if offset != 8191 and (raw >> 21 & 511) < 510 else None
            if self.position is None:
                self.clear(now, "position_invalid")
                self.interrupted_path = None
        elif address == 0x4B9:
            state = raw >> 22 & 3
            if state in (0, 2):
                self.interrupted_path = None
                self.reset_selection(now, "reroute_4b9")
            elif state == 1 and path not in (0, 63) and offset != 8191:
                if self.interrupted_path is not None and self.interrupted_path != path:
                    self.interrupted_path = None
                if self.selection is None or self.selection[0] != path:
                    self.reset_selection(now, "new_selected_path")
                self.selection = path, self.selection[1] if self.selection else now, now
                self.waiting_for_selection = False
        elif self.live(now) and self.selection and self.selection[0] == path:
            self.consume_stub(raw, offset, now)

    def consume_stub(self, raw, offset, now):
        branch = raw >> 24 & 255
        city = branch == 0xA9
        _, _, bit3, angle = a9(raw)
        if city:
            if (raw >> 21 & 7) != 0 or self.road[0] not in (0, 5):
                return
            if not bit3:
                if self.invalid_stub is None:
                    self.invalid_stub = now
                return
            if abs(angle) < 32:
                return
        elif branch != 0x49:
            return
        if not 1 <= offset <= 2000:
            return
        if city:
            self.invalid_stub = None
        side = 0 if (city and abs(angle) > 96) or not angle else 1 if angle < 0 else 2
        target = self.odometer + offset
        options = [p for p in self.points if p.side == side and p.city == city
                   and abs(p.target - target) <= window(city, offset)]
        if options:
            point = min(options, key=lambda p: abs(p.target - target))
            if not point.passed:
                point.target, point.last_seen, point.last_offset = target, now, offset
                self.log(now, "resend", point)
        else:
            point = Point(target, now, now, offset, side, city)
            self.points.append(point)
            self.log(now, "insert", point)
        self.points.sort(key=lambda p: p.target)
        for point in self.points[4:]:
            self.log(now, "capacity", point)
        del self.points[4:]

    def update(self, packets, now, speed, valid):
        self.events = []
        if not valid or not math.isfinite(speed) or (
            self.tick is not None and not fresh(now, self.tick, S // 2)
        ):
            self.clear(now, "invalid_drive" if not valid else "tick_gap")
            events = self.events
            self.__init__()
            self.events = events
            self.waiting_for_selection = True
            if not valid or not math.isfinite(speed):
                self.tick = now
                return
        if self.tick is not None:
            self.odometer += max(0, speed) * (now - self.tick) / S
        self.tick = now
        for point in self.points:
            if not point.passed and point.target + 3 < self.odometer:
                point.passed = True
                self.passed_at = now
                self.log(now, "passed_3m", point)
        for t, frames in packets:
            if fresh(now, t, S // 2):
                self.expire(t)
                for address, raw in frames:
                    self.consume(address, raw, t)
        self.expire(now)
        retained = []
        for point in self.points:
            if point.target + 20 >= self.odometer:
                retained.append(point)
            else:
                self.log(now, "retire_20m", point)
        self.points = retained

    def preview(self, route, control):
        if route.status == "recalculating":
            return 3, 0, None, False
        if route.status == "idle":
            return 1, 0, None, False
        if not self.selection:
            return (4 if self.waiting_for_selection else 1), 0, None, False
        _, epoch, _ = self.selection
        if not self.live(self.tick):
            return 4, epoch, None, False
        return 2, epoch, self.closest(control), self.interrupted_path is not None

    def closest(self, control):
        upcoming = [point for point in self.points if not point.passed]
        if not upcoming:
            return None
        point = upcoming[0]
        remaining = point.target - self.odometer
        if remaining > 2000:
            return None
        ambiguous = opposite = False
        for other in upcoming[1:]:
            gap = abs(other.target - point.target)
            ambiguous |= gap < 60
            if other.side != point.side:
                opposite |= gap < 60 or gap <= window(point.city, max(other.last_offset, point.last_offset))
        matches = (not point.city or not control or
                   (point.side == control[0].side and abs(remaining - control[1]) <= 15))
        in_range = (remaining <= 225 and point.last_offset <= 450 and self.road[0] in (0, 5)
                    if point.city else remaining <= 1000)
        connectable = (point.side != 0 and not ambiguous and not opposite and matches and in_range
                       and remaining >= 1 and self.tick - point.first_seen >= S
                       and self.invalid_stub is None
                       and (self.passed_at is None or point.last_seen > self.passed_at))
        return Candidate(point.first_seen, point.last_seen, max(1, remaining), point.last_offset,
                         0 if opposite else point.side, point.city, connectable)
