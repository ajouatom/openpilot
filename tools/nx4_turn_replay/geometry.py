"""Local-tile port of 13d7c4ce's city-turn and straight web preview."""

from bisect import bisect_left
from collections import defaultdict
from dataclasses import dataclass
import gzip
import math

EARTH = 40_075_016.68557849
SNAP = 2.5
MAPBOX_CLASSES = set("""
motorway trunk primary motorway_link trunk_link primary_link secondary tertiary
secondary_link tertiary_link street street_limited service
""".split())


def varint(data, index):
    result = 0
    for shift in range(0, 70, 7):
        byte = data[index]
        index += 1
        result |= (byte & 127) << shift
        if byte < 128:
            return result, index
    raise ValueError("overlong MVT varint")


def fields(data):
    index = 0
    while index < len(data):
        tag, index = varint(data, index)
        wire = tag & 7
        if wire == 0:
            value, index = varint(data, index)
        else:
            if wire == 2:
                length, index = varint(data, index)
            else:
                length = {1: 8, 5: 4}[wire]
            value = data[index:index + length]
            index += length
        yield tag >> 3, value


def multiple(data):
    if isinstance(data, int):
        yield data
        return
    index = 0
    while index < len(data):
        value, index = varint(data, index)
        yield value


def zig(value):
    return (value >> 1) ^ -(value & 1)


def mvt_value(data):
    for key, value in fields(data):
        if key == 1:
            return value.decode(errors="replace")
        if key == 7:
            return bool(value)
        if key in (4, 5):
            return value if value < 2**63 else value - 2**64
        if key == 6:
            return zig(value)
    return None


def lines(commands):
    x = y = index = 0
    points = []
    while index < len(commands):
        command = commands[index]
        index += 1
        kind, count = command & 7, command >> 3
        if kind == 1:
            if len(points) >= 2:
                yield points
            points = []
        for _ in range(count):
            x += zig(commands[index])
            y += zig(commands[index + 1])
            index += 2
            points.append((x, y))
    if len(points) >= 2:
        yield points


def tile_edges(path):
    _, tx, ty = map(int, path.stem.split("_"))
    for tag, layer in fields(gzip.decompress(path.read_bytes())):
        if tag != 3:
            continue
        members = defaultdict(list)
        for key, value in fields(layer):
            members[key].append(value)
        name, = members[1]
        if name not in (b"road", b"roads"):
            continue
        extent = members[5][0] if members[5] else 4096
        keys = [value.decode(errors="replace") for value in members[3]]
        values = [mvt_value(value) for value in members[4]]
        for feature in members[2]:
            props = defaultdict(list)
            for key, value in fields(feature):
                props[key].append(value)
            if props[3] != [2]:
                continue
            ids = [value for field in props[2] for value in multiple(field)]
            tags = {}
            for key, value in zip(ids[::2], ids[1::2]):
                tags.setdefault(keys[key], values[value])
            if name == b"road":
                if tags.get("class") not in MAPBOX_CLASSES:
                    continue
                level = {"bridge": 1, "tunnel": -1}.get(tags.get("structure"), 0)
            else:
                if (tags.get("kind") not in ("highway", "major_road", "minor_road", "other")
                        or tags.get("kind_detail") in ("platform", "pier", "raceway", "track")):
                    continue
                level = 1 if tags.get("is_bridge") else -1 if tags.get("is_tunnel") else 0
            flag = tags.get("oneway", tags.get("is_oneway"))
            oneway = 1 if flag in (1, "true", "yes", "1") else -1 if flag in (-1, "-1") else 0
            commands = [value for field in props[4] for value in multiple(field)]
            for line in lines(commands):
                points = [((tx + x / extent) / 32768, (ty + y / extent) / 32768) for x, y in line]
                for i, (a, b) in enumerate(zip(points, points[1:])):
                    yield a, b, level, i == 0, i == len(points) - 2, oneway


def bearing(a, b):
    return math.degrees(math.atan2(b[0] - a[0], b[1] - a[1]))


def turn(source, target):
    return (target - source + 180) % 360 - 180


def straight(options):
    options = sorted(options, key=lambda option: abs(option[0]))
    if options and abs(options[0][0]) <= 32:
        if len(options) == 1 or abs(options[1][0]) - abs(options[0][0]) >= 13:
            return options[0][1]
    return None


def project(a, b):
    x, y = b[0] - a[0], b[1] - a[1]
    along = -(a[0] * x + a[1] * y) / (x * x + y * y)
    fraction = min(max(along, 0), 1)
    point = a[0] + x * fraction, a[1] + y * fraction
    return along, fraction, point


def dedup(points):
    result = [points[0]]
    for point in points[1:]:
        if math.dist(point, result[-1]) >= .01:
            result.append(point)
    return result


class Graph:
    def __init__(self, edges):
        self.points = []
        self.adjacent = []
        self.cells = defaultdict(list)
        endpoints = defaultdict(list)
        for a, b, level, cap_a, cap_b, _ in edges:
            if cap_a:
                endpoints[level].append(a)
            if cap_b:
                endpoints[level].append(b)
        for a, b, level, _, _, oneway in edges:
            x, y = b[0] - a[0], b[1] - a[1]
            length = math.hypot(x, y)
            if length <= .25:
                continue
            splits = []
            for px, py in endpoints[level]:
                dx, dy = px - a[0], py - a[1]
                along = (dx * x + dy * y) / length
                if SNAP < along < length - SNAP and abs(dx * y - dy * x) / length < SNAP:
                    splits.append(along / length)
            previous = a
            for fraction in sorted(splits):
                point = a[0] + fraction * x, a[1] + fraction * y
                if math.dist(previous, point) > SNAP:
                    self.edge(previous, point, level, oneway)
                    previous = point
            self.edge(previous, b, level, oneway)

    def node(self, point, level):
        x, y = (math.floor(v / SNAP) for v in point)
        best, nearest = SNAP, None
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                for node in self.cells.get((x + dx, y + dy, level), ()):
                    distance = math.dist(point, self.points[node])
                    if distance < best:
                        best, nearest = distance, node
        if nearest is None:
            nearest = len(self.points)
            self.points.append(point)
            self.adjacent.append([])
            self.cells[x, y, level].append(nearest)
        return nearest

    def edge(self, a, b, level, oneway):
        a, b = self.node(a, level), self.node(b, level)
        if a != b:
            if oneway >= 0 and b not in self.adjacent[a]:
                self.adjacent[a].append(b)
            if oneway <= 0 and a not in self.adjacent[b]:
                self.adjacent[b].append(a)

    def start(self, heading):
        choices = []
        for a, adjacent in enumerate(self.adjacent):
            for b in adjacent:
                error = abs(turn(heading, bearing(self.points[a], self.points[b])))
                if error <= 40:
                    _, _, snapped = project(self.points[a], self.points[b])
                    meters = math.hypot(*snapped)
                    if meters <= 10:
                        choices.append((meters + .25 * error, a, b, snapped))
        choices.sort(key=lambda item: item[0])
        if not choices:
            return None
        score, a, b, snapped = choices[0]
        if any(old <= score + 3.5 and c not in (a, b) and d not in (a, b)
               for old, c, d, _ in choices[1:]):
            return None
        return a, b, snapped

    def outgoing(self, node, following):
        before, after = node, following
        for _ in range(8):
            if math.dist(self.points[node], self.points[after]) >= 22:
                break
            candidates = [n for n in self.adjacent[after] if n != before]
            if len(candidates) != 1 or candidates[0] == node:
                break
            before, after = after, candidates[0]
        return bearing(self.points[node], self.points[after])

    def competitor(self, a, b, traveled, end, direction, min_angle=45, max_angle=135):
        for _ in range(40):
            traveled += math.dist(self.points[a], self.points[b])
            if traveled > end:
                return False
            inbound = bearing(self.points[a], self.points[b])
            options = [(turn(inbound, self.outgoing(b, n)), n) for n in self.adjacent[b] if n != a]
            if len(options) > 1 and any(min_angle <= direction * angle <= max_angle for angle, _ in options):
                return True
            following = options[0][1] if len(options) == 1 else straight(options)
            if following is None:
                return False
            a, b = b, following
        return True

    def trace_turn(self, start, side, distance, long_tail, *, guided=False, city=True):
        previous, current, snapped = start
        points = [self.points[previous], snapped, self.points[current]]
        traveled = math.dist(snapped, points[-1])
        required, branch = (0 if guided else max(192, distance + 35)), None
        direction = -1 if side == 1 else 1
        min_angle, max_angle = (45, 135) if city else (16, 115)
        visited = {previous, current}
        for _ in range(512 if guided else 150):
            if branch is not None and traveled >= required:
                if guided and traveled > required:
                    end = points.pop()
                    last = points[-1]
                    fraction = 1 - (traveled - required) / math.dist(last, end)
                    points.append(tuple(a + (b - a) * fraction for a, b in zip(last, end)))
                return dedup(points), branch
            if branch is None and traveled > distance + 30:
                return None
            point = self.points[current]
            approach = next((p for p in reversed(points[:-1]) if math.dist(p, point) >= 18),
                            self.points[previous])
            inbound = bearing(approach, point)
            choices = [(turn(inbound, self.outgoing(current, n)), n)
                       for n in self.adjacent[current] if n not in visited]
            choices = [choice for choice in choices if abs(choice[0]) <= max_angle]
            fits = branch is None and traveled >= 1 and abs(traveled - distance) <= 30
            sides = [n for angle, n in choices if min_angle <= direction * angle <= max_angle]
            if fits and len(choices) >= 2 and sides:
                if len(sides) != 1 or not city and all(abs(angle) > 15 for angle, _ in choices):
                    return None
                following, = sides
                through = [(angle, n) for angle, n in choices if n != following and abs(angle) <= 32]
                if len(through) > 1 or guided and not city and through and abs(through[0][0]) > 15:
                    return None
                continuation = straight(through)
                if continuation is not None and self.competitor(
                    current, continuation, traveled, distance + (60 if guided else 30),
                    direction, min_angle, max_angle,
                ):
                    return None
                branch = point
                if long_tail:
                    required = max(required, traveled + 90)
            elif not fits and len(choices) == 1:
                angle, following = choices[0]
                if guided and branch is None and abs(angle) > 20:
                    return None
            elif guided and branch is not None and not city:
                return None
            else:
                following = choices[0][1] if len(choices) == 1 else straight(choices)
            if following is None:
                return None
            traveled += math.dist(point, self.points[following])
            points.append(self.points[following])
            visited.add(following)
            previous, current = current, following
        return None

    def trace_straight(self, start, limit=500, *, guided=False):
        previous, current, snapped = start
        before = self.points[previous]
        fraction = 25 / max(25, math.dist(before, snapped))
        points = [tuple(s + (b - s) * fraction for s, b in zip(snapped, before)), snapped]
        traveled = 0
        visited = {previous}
        for _ in range(512 if guided else 256):
            point = self.points[current]
            length = math.dist(points[-1], point)
            if traveled + length >= limit:
                fraction = (limit - traveled) / length if length > 0 else 0
                points.append(tuple(a + (b - a) * fraction for a, b in zip(points[-1], point)))
                traveled = limit
                break
            traveled += length
            points.append(point)
            visited.add(current)
            inbound = bearing(self.points[previous], point)
            choices = [n for n in self.adjacent[current] if n not in visited
                       and abs(turn(inbound, self.outgoing(current, n))) <= 20]
            if len(choices) != 1:
                break
            previous, current = current, choices[0]
        return (dedup(points), None) if traveled >= 25 else None

    def first_junction(self, start, horizon):
        previous, current, snapped = start
        traveled = math.dist(snapped, self.points[current])
        visited = {previous}
        for _ in range(512):
            if traveled > horizon:
                break
            visited.add(current)
            point = self.points[current]
            heading = bearing(self.points[previous], point)
            choices = [(turn(heading, self.outgoing(current, n)), n)
                       for n in self.adjacent[current] if n not in visited]
            choices = [(angle, n) for angle, n in choices if abs(angle) <= 135]
            if len(choices) > 1:
                return traveled
            if not choices or abs(choices[0][0]) > 20:
                break
            following = choices[0][1]
            traveled += math.dist(point, self.points[following])
            previous, current = current, following
        return None

    def earlier_competitor(self, start, side, distance, city):
        previous, current, snapped = start
        traveled = math.dist(snapped, self.points[current])
        direction = -1 if side == 1 else 1
        minimum, maximum = (45, 135) if city else (16, 115)
        for _ in range(512):
            if traveled >= distance - 30:
                return False
            point = self.points[current]
            heading = bearing(self.points[previous], point)
            choices = [(turn(heading, self.outgoing(current, n)), n)
                       for n in self.adjacent[current] if n != previous]
            if len(choices) > 1 and traveled >= distance - 60 and any(
                minimum <= direction * angle <= maximum for angle, _ in choices
            ):
                return True
            following = choices[0][1] if len(choices) == 1 else straight(choices)
            if following is None:
                return False
            traveled += math.dist(point, self.points[following])
            previous, current = current, following
        return True


def mercator(latitude, longitude):
    return (longitude + 180) / 360, (1 - math.asinh(math.tan(math.radians(latitude))) / math.pi) / 2


class TileMap:
    def __init__(self, root):
        self.tiles = {path.name: list(tile_edges(path)) for path in root.rglob("15_*.gz")}

    def match(self, fix, candidate, ego, needed):
        if ego not in self.tiles:
            return None
        lat, lon, heading, _ = fix
        origin = mercator(lat, lon)
        scale = EARTH * math.cos(math.radians(lat))

        def local(point):
            return ((point[0] - origin[0] + .5) % 1 - .5) * scale, (origin[1] - point[1]) * scale

        def geographic(point):
            x, y = origin[0] + point[0] / scale, origin[1] - point[1] / scale
            return (x % 1 - .5) * 360, math.degrees(math.atan(math.sinh(math.pi * (1 - 2 * y))))

        edges = []
        for key in sorted(needed, key=lambda k: tuple(reversed(k.split("_")[1:]))):
            for a, b, *rest in self.tiles.get(key, ()):
                a, b = local(a), local(b)
                if all(min(x, y) <= 550 and max(x, y) >= -550 for x, y in zip(a, b)):
                    edges.append((a, b, *rest))
        graph = Graph(edges)
        start = graph.start(heading)
        if start is None:
            return None
        if candidate:
            _, side, distance = candidate
            path = graph.trace_turn(start, side, distance, True) or graph.trace_turn(start, side, distance, False)
        else:
            path = graph.trace_straight(start)
        if path:
            points, branch = path
            return DisplayPath([geographic(p) for p in points], geographic(branch) if branch else None, candidate)
        return None

    def guided(self, fix, candidate, horizon, connectable, stop):
        lat, lon, heading, _ = fix
        origin = mercator(lat, lon)
        scale = EARTH * math.cos(math.radians(lat))
        radius = horizon + 120
        ego_x, ego_y = (math.floor(value * 32768) for value in origin)

        def radius_tiles(meters):
            step = meters / scale
            x, y = (value * 32768 for value in origin)
            step *= 32768
            return [(u, v) for v in range(math.floor(y - step), math.floor(y + step) + 1)
                    for u in range(math.floor(x - step), math.floor(x + step) + 1)]

        def key(x, y):
            return f"15_{x}_{y}.gz"

        wanted = radius_tiles(radius)
        wanted.sort(key=lambda point: math.dist(tuple(v + .5 for v in point), tuple(v * 32768 for v in origin)))
        within = candidate and candidate.remaining <= min(horizon, 225 if candidate.city or stop else 1000)
        critical = radius_tiles(candidate.remaining + 120) if connectable and within else [(ego_x, ego_y)]
        missing = [key(*tile) for tile in critical if key(*tile) not in self.tiles]
        info = {
            "ego_tile": key(ego_x, ego_y), "missing_critical_tiles": " ".join(missing),
            "missing_graph_tiles": " ".join(key(*tile) for tile in wanted if key(*tile) not in self.tiles),
            "graph_decision": "ego_tile_unavailable", "approach_cutoff_m": None,
        }
        if key(ego_x, ego_y) not in self.tiles:
            return None, info
        if missing:
            connectable = False

        def local(point):
            return ((point[0] - origin[0] + .5) % 1 - .5) * scale, (origin[1] - point[1]) * scale

        def geographic(point):
            x, y = origin[0] + point[0] / scale, origin[1] - point[1] / scale
            return (x % 1 - .5) * 360, math.degrees(math.atan(math.sinh(math.pi * (1 - 2 * y))))

        edges = []
        for tile in wanted:
            for a, b, *rest in self.tiles.get(key(*tile), ()):
                a, b = local(a), local(b)
                if all(min(x, y) <= radius and max(x, y) >= -radius for x, y in zip(a, b)):
                    edges.append((a, b, *rest))
        graph = Graph(edges)
        start = graph.start(heading)
        if start is None:
            info["graph_decision"] = "start_unmatched"
            return None, info
        if candidate and candidate.side and connectable and within:
            if graph.earlier_competitor(start, candidate.side, candidate.remaining, candidate.city):
                info["graph_decision"] = "earlier_competitor"
            else:
                path = graph.trace_turn(start, candidate.side, candidate.remaining, True,
                                        guided=True, city=candidate.city)
                if path:
                    points, branch = path
                    info["graph_decision"] = "turn_match"
                    return DisplayPath([geographic(p) for p in points], geographic(branch),
                                       candidate.identity), info
                info["graph_decision"] = "turn_unmatched"
        else:
            info["graph_decision"] = "critical_tiles_unavailable" if missing else "cut_only" if candidate else "straight"
        limit = min(horizon, max(0, candidate.remaining - 30)) if candidate else horizon
        if stop:
            junction = graph.first_junction(start, horizon)
            if junction is None:
                info["graph_decision"] = "continuity_no_verified_junction"
                return None, info
            limit = min(limit, max(0, junction - 30))
        info["approach_cutoff_m"] = limit
        path = graph.trace_straight(start, limit, guided=True)
        if path:
            points, _ = path
            return DisplayPath([geographic(p) for p in points], None,
                               candidate.identity if candidate else None), info
        return None, info


@dataclass
class Projection:
    distance: float
    lateral: float
    heading_error: float
    progress: float
    past_end: bool


def distance_m(a, b):
    rad = math.radians
    dlat, dlon = rad(b[1] - a[1]), rad(b[0] - a[0])
    h = math.sin(dlat / 2)**2 + math.cos(rad(a[1])) * math.cos(rad(b[1])) * math.sin(dlon / 2)**2
    return 12_742_017.6 * math.atan2(math.sqrt(h), math.sqrt(max(0, 1 - h)))


class DisplayPath:
    def __init__(self, points, branch, candidate):
        self.points = points
        self.distances = [0]
        for a, b in zip(points, points[1:]):
            self.distances.append(self.distances[-1] + distance_m(a, b))
        self.branch = branch
        self.turn_at = self.distances[points.index(branch)] if branch in points else None
        self.identity = candidate[:2] if candidate else None
        self.start = 0
        self.passed_at = None

    def project(self, fix, *, use_heading=True):
        lat, lon, heading, _ = fix
        scale = math.cos(math.radians(lat)) * 111_195
        points = [(((x - lon + 180) % 360 - 180) * scale, (y - lat) * 111_195) for x, y in self.points]
        best = None
        for i, (a, b) in enumerate(zip(points, points[1:])):
            length = math.dist(a, b)
            if length < .01:
                continue
            along, fraction, nearest = project(a, b)
            distance = math.hypot(*nearest)
            error = abs(turn(heading, bearing(a, b)))
            score = distance + (3 * min(error / 90, 1) if use_heading else 0)
            if best is None or score < best[0]:
                past = i + 2 == len(points) and along > 1
                lateral = abs(a[0] * b[1] - a[1] * b[0]) / length if past else distance
                progress = self.distances[i] + (along if past else fraction) * (self.distances[i + 1] - self.distances[i])
                best = score, Projection(distance, lateral, error, progress, past)
        return best[1] if best else None

    def same_road(self, other, fix):
        other_projection = other.project(fix)
        at = other_projection.progress + 25
        i = bisect_left(other.distances, at)
        if not 0 < i < len(other.distances):
            return False
        a, b = other.points[i - 1:i + 1]
        fraction = (at - other.distances[i - 1]) / (other.distances[i] - other.distances[i - 1])
        dlon, dlat = (b[0] - a[0] + 180) % 360 - 180, b[1] - a[1]
        h = math.degrees(math.atan2(dlon * math.cos(math.radians(fix[0])), dlat))
        overlap = self.project((a[1] + dlat * fraction, a[0] + dlon * fraction, h, fix[3]))
        return overlap and not overlap.past_end and overlap.lateral <= 5 and overlap.heading_error <= 20

    def approach(self, fix):
        if self.branch is None:
            return None
        index = self.points.index(self.branch)
        if index == 0:
            return None
        before = self.points[min(index - 1, bisect_left(self.distances, self.turn_at - 15, hi=index))]
        lat, lon, heading, _ = fix
        bx, by = self.branch
        scale = math.cos(math.radians(by)) * 111_195

        def local(lon, lat):
            return ((lon - bx + 180) % 360 - 180) * scale, (lat - by) * 111_195

        x, y = local(lon, lat)
        east, north = local(*before)
        length = math.hypot(east, north)
        if length <= .01:
            return None
        forward = -(x * east + y * north) / length
        lateral = abs(x * north - y * east) / length
        h = math.degrees(math.atan2(-east, -north))
        return forward, lateral <= 5 and abs(turn(h, heading)) < 12


class StockDisplay:
    """Replay the path switch and Hold behavior with tile-backed geometry."""

    def __init__(self):
        self.epoch = None
        self.path = None
        self.last_sample = self.deviation_since = self.deviated_at = None
        self.turn_after = self.passed_exit = None

    def update(self, epoch, now, fix, candidate, match):
        if epoch != self.epoch:
            self.__init__()
            self.epoch = epoch
        if candidate and (self.turn_after is not None and candidate[0] <= self.turn_after
                          or candidate[:2] == self.passed_exit):
            candidate = None
        if self.deviated_at is not None:
            if now - self.deviated_at < 20 and candidate is None:
                return "deviation_hidden", None
            self.deviation_since = self.deviated_at = self.passed_exit = None
        if self.last_sample is None or now - self.last_sample > 1.5:
            self.deviation_since = None
        self.last_sample = now
        identity = candidate[:2] if candidate else None
        dropped_turn = None
        if self.path:
            path = self.path
            projection = path.project(fix)
            since_turn = projection.progress - path.turn_at if path.turn_at is not None else 0
            next_turn = candidate is not None and identity != path.identity
            hold_expired = path.passed_at is not None and (
                since_turn >= 45 or now - path.passed_at >= 12
            )
            if ((projection.lateral > 14 or projection.heading_error > 40)
                    and not (path.passed_at is not None and next_turn)):
                if self.deviation_since is None:
                    self.deviation_since = now
                if now - self.deviation_since >= 2:
                    self.path = None
                    self.deviated_at, self.turn_after = now, round(now * 10**9)
                    return "deviation_hidden", None
                return ("no_match" if hold_expired else "deviation_grace"), None
            self.deviation_since = None
            if path.turn_at is not None:
                if since_turn >= 3 and path.passed_at is None:
                    path.passed_at = now
                if path.passed_at is not None:
                    if not next_turn and not hold_expired and since_turn < 45:
                        return "passed_hold", None
                    self.passed_exit = path.identity
                    if identity == self.passed_exit:
                        candidate = None
                elif identity == path.identity or (candidate is None and since_turn >= -20):
                    return "turn_hold", None
                else:
                    dropped_turn = path.branch
                if not next_turn:
                    self.path = None
            else:
                remaining = path.distances[-1] - projection.progress
                if projection.past_end:
                    self.path = None
                elif candidate is None and (remaining >= 140 or projection.progress - path.start < 50):
                    return "straight_hold", None
        proposed = match(candidate)
        if proposed is not None:
            projection = proposed.project(fix)
            if projection and projection.distance <= 10 and projection.heading_error <= 40:
                proposed.start = projection.progress
                self.path = proposed
                return ("turn_match" if proposed.branch else "straight_match"), dropped_turn
        return "no_match", dropped_turn
