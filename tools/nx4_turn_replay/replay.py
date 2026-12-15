"""V0 raw-frame tally and tile-free SelectedTurn replay for baseline 13d7c4ce."""

import argparse
from bisect import bisect_left, bisect_right
from collections import Counter, defaultdict
import csv
from dataclasses import dataclass
from datetime import datetime, time, timedelta, timezone
import json
import math
from pathlib import Path
import pickle
from statistics import median

from geometry import StockDisplay, TileMap, distance_m

S = 10**9
FF = 2**64 - 1
KST = timezone(timedelta(hours=9))


def fresh(now, at, limit):
    return at is not None and 0 <= now - at <= limit


def bits(raw):
    return raw & 8191, raw >> 13 & 63


def a9(raw):
    offset, path = bits(raw)
    return offset, path, bool(raw & (8 << 32)), ((raw >> 40 & 255) ^ 128) - 128


def city_geometry(offset, angle):
    return 1 <= offset <= 2000 and 32 <= abs(angle) <= 96


@dataclass
class Turn:
    target: float
    angle: int
    stamp: int
    ambiguous: bool = False

    @property
    def side(self):
        return 1 if self.angle < 0 else 2


class SelectedTurn:
    """Port of selected_turn.rs with diagnostic reasons for removed points."""

    def __init__(self):
        self.tick = None
        self.odometer = 0
        self.selection = None
        self.road = None
        self.position = None
        self.points = []
        self.changes = []

    def clear(self, reason):
        for point in self.points:
            self.changes.append((reason, point, point.target - self.odometer))
        self.points.clear()

    def reset(self, reason):
        self.clear(reason)
        self.tick = self.selection = self.road = self.position = None
        self.odometer = 0

    def live(self, t):
        return (
            self.road and self.road[0] in (0, 5) and fresh(t, self.road[1], S)
            and fresh(t, self.position, S)
        )

    def consume(self, at, address, raw):
        offset, path = bits(raw)
        if address == 0x4A3:
            self.road = raw & 7, at
        elif address == 0x4B4:
            self.position = at if offset != 8191 and (raw >> 21 & 511) < 510 else None
        elif address == 0x4B9 and raw != FF:
            route = raw >> 22 & 3
            selected = path if route == 1 and path not in (0, 63) and offset != 8191 else None
            prior = self.selection[0] if self.selection else None
            if selected is None or selected != prior:
                self.clear("4B9_selection")
            self.selection = (selected, at) if selected is not None else None
        elif (address == 0x4BF and self.live(at) and self.selection
              and self.selection[0] == path and fresh(at, self.selection[1], 45 * S)
              and (raw >> 24 & 255) == 0xA9 and (raw >> 21 & 7) == 0):
            _, _, bit3, angle = a9(raw)
            if not bit3:
                self.selection = None
                self.clear("bit3_clear")
                return
            if not city_geometry(offset, angle):
                return
            target = self.odometer + offset
            for point in self.points:
                if abs(point.target - target) < 15:
                    point.ambiguous |= point.side != (1 if angle < 0 else 2)
                    return
            point = Turn(target, angle, at)
            for other in self.points:
                if abs(other.target - target) < 60 and abs(other.angle + angle) * 1.40625 > 135:
                    point.ambiguous = other.ambiguous = True
            self.points.append(point)
            self.points.sort(key=lambda p: p.target)
            del self.points[32:]
            self.changes.append(("insert", point, offset))

    def update(self, now, speed, driving, packets):
        self.changes = []
        if not driving or not math.isfinite(speed):
            self.reset("invalid_or_not_drive")
            return None
        if self.tick is not None:
            if fresh(now, self.tick, S // 2):
                self.odometer += max(0, speed) * (now - self.tick) / S
            else:
                self.reset("tick_gap")
        self.tick = now
        if self.selection and not fresh(now, self.selection[1], 45 * S):
            self.selection = None
            self.clear("selection_45s")
        for at, frames in packets:
            if fresh(now, at, S // 2):
                for address, raw in frames:
                    self.consume(at, address, raw)
        if not self.live(now):
            self.clear("road_or_position_stale")
        retained = []
        for point in self.points:
            remaining = point.target - self.odometer
            if not fresh(now, point.stamp, 45 * S):
                self.changes.append(("point_45s", point, remaining))
            elif remaining < -20:
                self.changes.append(("passed_20m", point, remaining))
            else:
                retained.append(point)
        self.points = retained
        if retained:
            point = retained[0]
            remaining = point.target - self.odometer
            if not point.ambiguous and now - point.stamp >= S and 1 <= remaining <= 225:
                return point, remaining
        return None


def quantiles(values):
    if not values:
        return None
    values = sorted(values)
    return {
        "count": len(values), "min": round(values[0], 6),
        "median": round(median(values), 6),
        "p95": round(values[math.ceil(.95 * len(values)) - 1], 6),
        "max": round(values[-1], 6),
    }


def kst(t, offset):
    return datetime.fromtimestamp((t + offset) / S, KST).isoformat(timespec="milliseconds") if offset else ""


def tile_keys(fix, scale):
    lat, lon, _, _ = fix
    cos = math.cos(math.radians(lat))
    x = (lon + 180) / 360
    y = (1 - math.asinh(math.tan(math.radians(lat))) / math.pi) / 2
    size = 32768
    radius = ((256 / math.sqrt(2) + 64) * scale + 16) / (40_075_016.68557849 * cos)
    ego = f"15_{math.floor(x * size)}_{math.floor(y * size)}.gz"
    needed = {
        f"15_{ix}_{iy}.gz"
        for ix in range(math.floor((x - radius) * size), 1 + math.floor((x + radius) * size))
        for iy in range(math.floor((y - radius) * size), 1 + math.floor((y + radius) * size))
    }
    return ego, needed


def read_inputs(cache):
    groups = defaultdict(list)
    for file in cache.glob("*.pkl"):
        with file.open("rb") as stream:
            route, segment, _ = pickle.load(stream)
        groups[route].append((segment, file))
    return {route: sorted(paths) for route, paths in sorted(groups.items())}


def read_route(paths):
    for segment, file in paths:
        with file.open("rb") as stream:
            _, _, rows = pickle.load(stream)
        for t, kind, payload in rows:
            yield segment, t, kind, payload


def load_yaw_references(path, routes):
    if path is None:
        return {}
    references = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(references, dict):
        raise ValueError("Expected a JSON object keyed by route identifier.")
    by_route = {}
    for selector, points in references.items():
        if not selector.strip() or not isinstance(points, list):
            raise ValueError("Expected a nonempty route identifier and a list of reference rows.")
        for point in points:
            try:
                if not isinstance(point, list):
                    raise ValueError
                offset, side, received, peak = point
                if (type(offset) is not int or offset <= 0 or type(side) is not int or side not in (1, 2)
                        or any(len(value) != 12 or time.fromisoformat(value).isoformat(timespec="milliseconds") != value
                               for value in (received, peak))):
                    raise ValueError
            except (TypeError, ValueError):
                raise ValueError("Expected [offset_m, side (1 or 2), received_kst, yaw_peak_kst] "
                                 "with times formatted as HH:MM:SS.mmm.") from None
        # The original offline table used fragments of cache route identifiers.
        matches = [selector] if selector in routes else [route for route in routes if selector in route]
        if len(matches) > 1 or any(route in by_route for route in matches):
            raise ValueError("Ambiguous yaw reference route. Use exact cache route identifiers.")
        if matches:
            by_route[matches[0]] = points
    return by_route


def tally(route, rows, emit, yaw_references=()):
    """Match by active selection, side and fixed absolute projected target."""
    car = [(t, row[0]) for _, t, kind, row in rows if kind == "car"]
    times, distance = [], []
    last = None
    total = 0
    for t, speed in sorted(car):
        if last is not None and t - last <= S // 2:
            total += max(0, speed) * (t - last) / S
        times.append(t)
        distance.append(total)
        last = t
    if not car:
        return {}
    clocks = [payload - t for _, t, kind, payload in rows if kind == "clock"]
    offset = median(clocks) if clocks else None
    frames = sorted((
        (t, seq, seg, address, raw)
        for seq, (seg, t, kind, payload) in enumerate(rows) if kind == "can"
        for address, raw in payload if address in (0x4B9, 0x4BF)
    ), key=lambda frame: frame[:2])
    signals = [(t, raw >> 22 & 3, bits(raw)[1]) for t, _, _, addr, raw in frames
               if addr == 0x4B9 and raw != FF]
    route_times = [t for t, _, _ in signals]
    counter, next_routes, next_changes = Counter(), Counter(), Counter()
    active = None
    route_at = None
    last_a9 = None
    groups = []
    observed_groups = []
    pending = []
    recoveries = []
    intervals, drift, relative = [], [], []
    for t, _, seg, address, raw in frames:
        offset_m, path = bits(raw)
        if address == 0x4B9:
            if raw == FF:
                counter["4b9_ff"] += 1
                continue
            state = raw >> 22 & 3
            selected = path if state == 1 and path not in (0, 63) and offset_m != 8191 else None
            if selected != active or not fresh(t, route_at, 45 * S):
                groups.clear()
                pending.clear()
            active, route_at = selected, t
            continue
        if (raw >> 24 & 255) != 0xA9:
            continue
        _, _, bit3, angle = a9(raw)
        subtype = raw >> 21 & 7
        selected = path == active and fresh(t, route_at, 45 * S)
        geometry = subtype == 0 and city_geometry(offset_m, angle)
        counter[f"a9_bit{int(bit3)}"] += 1
        counter[f"a9_bit{int(bit3)}_selected"] += int(selected)
        counter[f"a9_bit{int(bit3)}_selected_subtype0"] += int(selected and subtype == 0)
        counter[f"a9_bit{int(bit3)}_selected_geometry"] += int(selected and geometry)
        cell = min(len(distance) - 1, max(0, bisect_right(times, t) - 1))
        target = distance[cell] + offset_m
        if not bit3:
            upcoming = bisect_right(route_times, t)
            next_signal = signals[upcoming] if upcoming < len(signals) else None
            if next_signal:
                _, next_state, next_path = next_signal
            else:
                next_state = next_path = None
            next_routes[str(next_state)] += 1
            if raw != last_a9:
                next_changes[str(next_state)] += 1
            if selected and subtype == 0:
                pending.append((t, seg, path, offset_m, angle, target))
            emit("bit3_zero", {
                "route": route, "segment": seg, "kst": kst(t, offset), "mono_ns": t,
                "path": path, "offset_m": offset_m, "angle_deg": angle * 1.40625,
                "subtype": subtype, "selected": selected, "payload_changed": raw != last_a9,
                "next_4b9": next_state, "next_4b9_path": next_path,
                "next_4b9_delay_s": (next_signal[0] - t) / S if next_signal else None,
            })
        elif selected and geometry:
            for prior in pending:
                prior_at, _, prior_path, _, prior_angle, prior_target = prior
                if (prior_path == path and (prior_angle < 0) == (angle < 0)
                        and abs(target - prior_target) <= max(15, .06 * offset_m)):
                    recoveries.append((t - prior_at) / S)
            pending = [prior for prior in pending if not (
                prior[2] == path and (prior[4] < 0) == (angle < 0)
                and abs(target - prior[5]) <= max(15, .06 * offset_m)
            )]
            compatible = [
                group for group in groups
                if group["side"] == (1 if angle < 0 else 2)
                and group["last_target_m"] >= distance[cell] - 20
                and abs(group["last_target_m"] - target) <= max(15, .06 * offset_m)
            ]
            if len(compatible) == 1:
                group = compatible[0]
                dt = (t - group["last_mono_ns"]) / S
                change = target - group["last_target_m"]
                intervals.append(dt)
                drift.append(change)
                relative.append(abs(change) / offset_m)
                counter["repeat_with_offset_change"] += int(offset_m != group["last_offset_m"])
                group.update(last_mono_ns=t, last_offset_m=offset_m, last_target_m=target,
                             count=group["count"] + 1)
                emit("repeats", {
                    "route": route, "segment": seg, "kst": kst(t, offset), "mono_ns": t,
                    "first_mono_ns": group["first_mono_ns"], "side": group["side"],
                    "offset_m": offset_m, "target_delta_m": change,
                    "target_delta_over_offset": abs(change) / offset_m, "interval_s": dt,
                })
            else:
                counter["ambiguous_repeat_association"] += int(len(compatible) > 1)
                group = {
                    "route": route, "segment": seg, "path": path, "side": 1 if angle < 0 else 2,
                    "kst": kst(t, offset), "first_mono_ns": t, "last_mono_ns": t,
                    "first_offset_m": offset_m, "last_offset_m": offset_m,
                    "first_target_m": target, "last_target_m": target, "count": 1,
                }
                groups.append(group)
                observed_groups.append(group)
                emit("groups", group)
        last_a9 = raw
    if yaw_references and offset is not None:
        audit_distances(route, observed_groups, times, distance, offset, emit, yaw_references)
    return {
        **counter, "reception_intervals_s": quantiles(intervals), "target_delta_m": quantiles(drift),
        "abs_target_delta_over_offset": quantiles(relative),
        "next_4b9_after_bit0": dict(next_routes), "next_4b9_after_changed_bit0": dict(next_changes),
        "matched_bit1_recovery_s": quantiles(recoveries),
        "matched_bit1_within_2s": sum(delta <= 2 for delta in recoveries),
    }


def audit_distances(route, groups, times, station, clock, emit, references):
    for offset, side, received, peak in references:
        group = next((group for group in groups if group["first_offset_m"] == offset
                      and group["side"] == side and group["kst"][11:23] == received), None)
        if group is None:
            continue
        day = group["kst"][:10]
        wall_peak = datetime.fromisoformat(f"{day}T{peak}+09:00")
        peak_ns = round(wall_peak.timestamp() * S) - clock
        i = bisect_left(times, peak_ns)
        if not 0 < i < len(times) or times[i] - times[i - 1] > S // 2:
            continue
        fraction = (peak_ns - times[i - 1]) / (times[i] - times[i - 1])
        peak_station = station[i - 1] + fraction * (station[i] - station[i - 1])
        delta = group["first_target_m"] - peak_station
        emit("yaw_distance", {
            "route": route, "segment": group["segment"], "first_received_kst": group["kst"],
            "side": side, "raw_offset_m": offset, "yaw_peak_kst": wall_peak.isoformat(timespec="milliseconds"),
            "target_minus_yaw_peak_m": delta, "bias_over_first_offset": delta / offset,
            "nearest_rlog_car_state_ns": times[i],
        })


def replay(route, rows, tile_map, emit):
    decoder = SelectedTurn()
    path_display = StockDisplay()
    tiles = set(tile_map.tiles)
    packets = []
    route_state = "idle"
    epoch = None
    bad_can = None
    clock = fix = None
    previous_display = previous_hint = previous_logged = None
    last_probe = 0
    last_map_probe = 0
    matched_turn = None
    distance = 0
    last_car = None
    counters = Counter()
    tile_inventory = Counter()
    for seg, t, kind, payload in rows:
        if kind == "clock":
            clock = payload - t
        elif kind == "can":
            packets.append((t, payload))
        elif kind in ("gps", "oem"):
            if (0 < abs(payload[0]) <= 85 and abs(payload[1]) <= 180
                    and math.isfinite(payload[2]) and payload[3] >= 0):
                fix = t, payload, kind
        elif kind == "car":
            speed, standstill, valid, drive, side, meters, status, logged_epoch, logged_side, logged_stamp, city, logged_meters, yaw = payload[:13]
            driving = valid and drive
            if last_car is not None and fresh(t, last_car, S // 2):
                distance += max(0, speed) * (t - last_car) / S
            last_car = t
            hint = decoder.update(t, speed, driving, packets)

            web_now = max(t, packets[-1][0]) if packets else t
            if not valid:
                bad_can = bad_can or web_now
            if bad_can is not None and web_now - bad_can >= 3 * S:
                route_state, epoch = "idle", None
            for at, frames in packets:
                if bad_can is not None and web_now - bad_can >= 3 * S and (not valid or at < bad_can + 3 * S):
                    continue
                for address, raw in frames:
                    if address != 0x4B9 or raw == FF:
                        continue
                    if route_state == "recalculating" and at - epoch >= 10 * S:
                        route_state, epoch = "idle", None
                    state = raw >> 22 & 3
                    if state == 1 and route_state != "active":
                        route_state, epoch = "active", at
                    elif state in (0, 2) and route_state == "active":
                        route_state, epoch = "recalculating", at
            if valid:
                bad_can = None
            if route_state == "recalculating" and web_now - epoch >= 10 * S:
                route_state, epoch = "idle", None
            packets.clear()

            actual_fix = fix[1] if fix and fresh(t, fix[0], S - 1) else None
            valid_turn = hint and route_state == "active" and hint[0].stamp > epoch
            display = route_state
            if route_state == "active":
                if standstill or speed < 3 or actual_fix and actual_fix[3] < 3:
                    display = "hold"
                elif not actual_fix:
                    display = "position"
                else:
                    display = "turn_request" if valid_turn else "straight_request"
            ego, needed = tile_keys(actual_fix, 2.7) if actual_fix else ("", set())
            row = {
                "route": route, "segment": seg, "kst": kst(t, clock), "mono_ns": t,
                "replay_route": route_state, "replay_epoch": epoch, "display_input": display,
                "speed_m_s": speed, "standstill": standstill, "station_m": distance,
                "fix_kind": fix[2] if actual_fix else "", "ego_tile": ego,
                "cached_ego_tile": ego in tiles, "missing_display_tiles": " ".join(sorted(needed - tiles)),
                "replay_side": hint[0].side if hint else 0,
                "replay_stamp": hint[0].stamp if hint else 0,
                "replay_remaining_m": hint[1] if hint else None,
                "logged_side": side, "logged_remaining_m": meters,
                "logged_status": status, "logged_epoch": logged_epoch,
                "logged_display_side": logged_side, "logged_display_city": city,
                "logged_display_stamp": logged_stamp, "logged_display_remaining_m": logged_meters,
                "yaw_deg_s": yaw,
            }
            counters[f"display_input_{display}"] += 1
            if display in ("turn_request", "straight_request"):
                tile_inventory[ego] += 1
            counters["logged_turn_samples"] += bool(side)
            counters["replay_turn_samples"] += bool(hint)
            counters["replay_side_matches_logged"] += row["replay_side"] == side
            counters["car_samples"] += 1
            if display != previous_display or t - last_probe >= S // 2:
                emit("replay_timeline", row)
                last_probe = t
            current_hint = row["replay_side"], row["replay_stamp"]
            logged_hint = side, logged_stamp
            if (current_hint, logged_hint) != (previous_hint, previous_logged):
                emit("hint_transitions", row)
            for reason, point, remaining in decoder.changes:
                counters[reason] += 1
                emit("point_lifetime", {
                    **row, "event": reason, "point_first_mono_ns": point.stamp,
                    "point_age_s": (t - point.stamp) / S, "point_side": point.side,
                    "point_remaining_m": remaining, "point_ambiguous": point.ambiguous,
                })
            if t - last_map_probe >= S // 2:
                last_map_probe = t
                if path_display.epoch is not None and epoch != path_display.epoch:
                    path_display = StockDisplay()
                    matched_turn = None
                outcome, dropped = display, None
                if display in ("turn_request", "straight_request"):
                    turn = (hint[0].stamp, hint[0].side, hint[1]) if valid_turn else None
                    outcome, dropped = path_display.update(
                        epoch, t / S, actual_fix, turn,
                        lambda candidate: tile_map.match(actual_fix, candidate, ego, needed),
                    )
                path = path_display.path
                if path and path.branch:
                    matched_turn = path.branch
                junction = matched_turn
                crossing_distance = crossing_ahead = crossing_relative = crosses = None
                if junction and path and not path.branch:
                    crossing = path.project((junction[1], junction[0], 0, 0), use_heading=False)
                    crossing_distance = crossing.distance
                    # Interpolation is clamped to the visible path; overrun is not route coverage.
                    crossing_ahead = max(0, path.distances[-1] - crossing.progress)
                    if actual_fix:
                        crossing_relative = crossing.progress - path.project(actual_fix).progress
                        crosses = crossing_distance <= 3 and crossing_ahead > 5 and crossing_relative >= 0
                counters[f"web_geometry_{outcome}"] += 1
                emit("display_map", {
                    **row, "latitude": actual_fix[0] if actual_fix else None,
                    "longitude": actual_fix[1] if actual_fix else None,
                    "heading": actual_fix[2] if actual_fix else None,
                    "geometry_result": outcome,
                    "geometry_side": path.identity[1] if path and path.identity else None,
                    "geometry_vertex": len(path.points) if path else None,
                    "geometry_turn_m": (
                        path.turn_at - path.project(actual_fix).progress
                        if path and path.turn_at is not None and actual_fix else None
                    ),
                    "dropped_turn": dropped,
                    "last_turn_junction": junction,
                    "distance_to_last_turn_junction_m": (
                        distance_m((actual_fix[1], actual_fix[0]), junction) if actual_fix and junction else None
                    ),
                    "straight_closest_to_junction_m": crossing_distance,
                    "straight_length_after_junction_projection_m": crossing_ahead,
                    "junction_ahead_of_ego_on_straight_m": crossing_relative,
                    "straight_crosses_last_turn_junction": crosses,
                    "matched_path_lonlat": (
                        json.dumps(path.points) if path and outcome in ("turn_match", "straight_match") else ""
                    ),
                })
            previous_display, previous_hint, previous_logged = display, current_hint, logged_hint
    return {**counters, "ego_tiles_at_display_motion": dict(tile_inventory)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("cache", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--tiles", type=Path, required=True)
    parser.add_argument("--yaw-references", type=Path, help="Optional local JSON of yaw reference rows")
    args = parser.parse_args()
    inputs = read_inputs(args.cache)
    try:
        yaw_references = load_yaw_references(args.yaw_references, inputs)
    except (OSError, ValueError) as error:
        parser.error(f"--yaw-references: {error}")
    args.out.mkdir(parents=True, exist_ok=True)
    tile_map = TileMap(args.tiles)
    result, evidence = {}, defaultdict(list)
    for route, paths in inputs.items():
        rows = list(read_route(paths))
        emit = lambda name, row: evidence[name].append(row)
        result[route] = {"segments": [segment for segment, _ in paths],
                         **tally(route, rows, emit, yaw_references.get(route, ()))}
        result[route]["baseline"] = replay(route, rows, tile_map, emit)
    for key, rows in evidence.items():
        with (args.out / f"{key}.csv").open("w", newline="") as file:
            writer = csv.DictWriter(file, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
    (args.out / "summary.json").write_text(json.dumps(result, indent=2) + "\n")


if __name__ == "__main__":
    main()
