"""Replay current display-only guidance against the same Tucson rlog windows."""

import argparse
from ast import literal_eval
from collections import Counter, defaultdict
import csv
from hashlib import sha256
import json
import math
from pathlib import Path

from current_card import DisplayTurns, RouteTracker
from geometry import StockDisplay, TileMap
from replay import S, SelectedTurn, fresh, kst, read_inputs, read_route

SOURCE_FILES = (
    "rust/crates/card/src/brands/hyundai/navigation/display_turn.rs",
    "rust/crates/card/src/brands/hyundai/navigation/display_route.rs",
    "rust/crates/card/src/brands/hyundai/navigation/selected_turn.rs",
    "rust/crates/mapsd/src/stock_display.rs", "rust/crates/mapsd/src/stock_route.rs",
    "rust/crates/mapsd/src/renderer.rs", "rust/crates/mapsd/src/tiles.rs",
    "rust/crates/mapsd/src/main.rs", "rust/crates/mapsd/src/web_stock.rs",
)


class GuidedDisplay(StockDisplay):
    def __init__(self):
        super().__init__()
        self.passed_at_ns = 0
        self.connected = False
        self.continuity_restored = False

    def update_guidance(self, epoch, now, fix, candidate, horizon, stop, tiles):
        connectable = bool(candidate and candidate.connectable and (
            epoch != self.epoch or candidate.last_seen > self.passed_at_ns
        ))
        if epoch != self.epoch:
            self.__init__()
            self.epoch = epoch
        stop &= not self.continuity_restored
        self.connected = False
        info = {"graph_decision": "", "ego_tile": "", "missing_critical_tiles": "",
                "missing_graph_tiles": "", "approach_cutoff_m": None}
        suppressed = False
        if candidate and self.turn_after is not None and candidate.stamp <= self.turn_after:
            candidate = None
            suppressed = True
        info["deviation_filtered_candidate"] = suppressed
        if self.deviated_at is not None:
            if now - self.deviated_at < 20 and not candidate:
                return "route_position", info
            self.deviated_at = self.deviation_since = self.passed_exit = None
        if self.last_sample is None or now - self.last_sample > 1.5:
            self.deviation_since = None
        self.last_sample = now
        if candidate and candidate.identity == self.passed_exit:
            candidate = None
        identity = candidate.identity if candidate else None
        if self.path:
            path = self.path
            projection = path.project(fix)
            approach = path.approach(fix)
            has_turn = path.turn_at is not None
            reached = (has_turn and projection.progress >= path.turn_at + 3
                       and projection.lateral <= 14 and projection.heading_error <= 40
                       and approach is not None and not approach[1])
            different = identity is not None and identity != path.identity
            lost = path.identity is not None and identity is None and not reached
            uncertain = has_turn and not connectable and not reached
            if path.passed_at is None and (different or lost or uncertain or stop and not has_turn):
                self.path = None
        if self.path:
            path = self.path
            projection = path.project(fix)
            since_turn = projection.progress - path.turn_at if path.turn_at is not None else 0
            next_turn = candidate is not None and identity != path.identity
            hold_expired = path.passed_at is not None and (since_turn >= 45 or now - path.passed_at >= 12)
            approach = path.approach(fix)
            missed = approach is not None and approach[1] and approach[0] >= 45 and path.passed_at is None
            if (projection.lateral > 14 or projection.heading_error > 40 or missed) and not (
                path.passed_at is not None and next_turn
            ):
                if self.deviation_since is None:
                    self.deviation_since = now
                if missed or now - self.deviation_since >= 2:
                    self.path = None
                    self.deviated_at = now
                    self.turn_after = round(now * S)
                    return "route_position", info
                return ("route_match" if hold_expired else "deviation_grace"), info
            self.deviation_since = None
            if path.turn_at is not None:
                if since_turn >= 3 and (approach is None or not approach[1]) and path.passed_at is None:
                    path.passed_at = now
                    self.passed_at_ns = round(now * S)
                    connectable = False
                if path.passed_at is not None:
                    if not next_turn and not hold_expired and since_turn < 45:
                        self.connected = candidate is not None
                        return "passed_hold", info
                    self.passed_exit = path.identity
                    if candidate and candidate.identity == self.passed_exit:
                        candidate = None
                elif identity == path.identity or (candidate is None and since_turn >= -20):
                    if candidate and abs(candidate.remaining + since_turn) <= 30:
                        self.connected = True
                        return "turn_hold", info
                self.path = None
            else:
                remaining = path.distances[-1] - projection.progress
                if projection.past_end:
                    self.path = None
                elif candidate is None and (remaining >= .4 * horizon or projection.progress - path.start < 50):
                    return "straight_hold", info
        if candidate:
            self.path = None
        new, info = tiles.guided(fix, candidate, horizon, connectable, stop)
        info["deviation_filtered_candidate"] = suppressed
        if new:
            projection = new.project(fix)
            if projection and projection.distance <= 10 and projection.heading_error <= 40:
                new.start = projection.progress
                if self.path is None or candidate or self.path.turn_at is not None or self.path.same_road(new, fix):
                    self.connected = new.turn_at is not None
                    if stop and self.connected:
                        self.continuity_restored = True
                    self.path = new
                    return ("turn_match" if self.connected else "straight_match"), info
        return ("straight_hold" if self.path else "tiles" if info["graph_decision"] == "ego_tile_unavailable"
                else "route_match"), info


class RecordedInputs:
    """Use rlog event time as receive time for mapsd's local source and pose policy."""

    def __init__(self):
        self.topic = {}

    def update(self, name, now, values):
        self.topic[name] = now, values

    def read(self, name, now, max_age):
        old = self.topic.get(name)
        return old[1] if old and fresh(now, old[0], max_age - 1) else None

    def external(self, now):
        carrot = self.read("carrotMan", now, S)
        nav = self.topic.get("navRoute")
        return bool(
            carrot and carrot[0] and carrot[-1]
            or self.read("carrotNavi", now, S)
            or self.read("navInstructionCarrot", now, 2 * S)
            or nav and nav[1][1] and (not nav[1][0] or nav[1][2])
        )

    def position(self, now, standstill, speed):
        carrot = self.read("carrotMan", now, S // 2)
        if carrot:
            valid, headed, stamp, fixed, lat, lon, heading, velocity, _ = carrot
            if (valid and (headed or standstill and abs(speed) < .1) and fixed > 0
                    and fresh(now, fixed, 2 * S - 1) and fresh(now, stamp, S // 2 - 1)
                    and abs(lat) <= 85.05112878 and abs(lon) <= 180
                    and all(math.isfinite(v) for v in (lat, lon, heading, velocity))):
                return (lat, lon, heading if headed else math.nan, max(0, velocity)), "carrotMan"
        gps = []
        for name in ("gpsLocation", "gpsLocationExternal"):
            point = self.read(name, now, 2 * S)
            if point and point[0] and all(math.isfinite(value) for value in point[1:]):
                _, lat, lon, heading, velocity = point
                if abs(lat) <= 85.05112878 and abs(lon) <= 180:
                    gps.append((self.topic[name][0], (lat, lon, heading, max(0, velocity)), name))
        if gps:
            _, fix, name = max(gps)
            return fix, name
        return None, ""


def current_replay(route_name, rows, tiles, emit, interval, junction):
    selected, tracker, display_turns = SelectedTurn(), RouteTracker(), DisplayTurns()
    inputs = RecordedInputs()
    display = GuidedDisplay()
    packets = []
    clock = None
    last_probe = 0
    visible = None
    previous_state = previous_epoch = None
    previous_key = None
    previous_display_distance = None
    band = 0
    counters = Counter()
    for segment, t, kind, payload in rows:
        if kind == "clock":
            clock = payload - t
        elif kind == "can":
            packets.append((t, payload))
        elif kind != "car":
            inputs.update(kind, t, payload)
        else:
            speed, standstill, can_valid, drive = payload[:4]
            gear, valid = payload[13:]
            control = selected.update(t, speed, can_valid and drive, packets)
            tracker.update(packets, t, can_valid)
            display_turns.update(packets, t, speed, can_valid and drive)
            packets.clear()
            status, epoch, candidate, lost = display_turns.preview(tracker, control)
            state = status, epoch, lost, candidate.stamp if candidate else 0, bool(candidate and candidate.connectable)
            fix, fix_kind = inputs.position(t, standstill, speed)
            if gear in ("park", "reverse") or inputs.external(t):
                target = "off"
            elif status == 1:
                target = "route"
            elif status == 3:
                target = "route_recalculating"
            elif status != 2 or not epoch or not valid or not fix or not math.isfinite(fix[2]) or not math.isfinite(speed):
                target = "position"
            else:
                if standstill or speed < 3 or fix[3] < 3:
                    target = "hold"
                else:
                    target = "active"
            if target == "off":
                target_epoch = 0
            else:
                target_epoch = epoch
            if target in ("hold", "active"):
                while band < 2 and speed * 3.6 >= (45, 85)[band]:
                    band += 1
                while band > 0 and speed * 3.6 < (35, 75)[band - 1]:
                    band -= 1
            horizon = 2000 if band == 2 and not (candidate and candidate.city) else 1000
            target_turn = candidate if target in ("hold", "active") else None
            key = (target_epoch, "active" if target in ("hold", "active") else target,
                   target_turn.identity if target_turn else None, bool(target_turn and target_turn.connectable),
                   lost and target in ("hold", "active"))
            new_distance = target_turn.remaining if target_turn else None
            jumped = (previous_display_distance is not None and new_distance is not None
                      and abs(previous_display_distance - new_distance) > 25)
            if key != previous_key or jumped:
                visible = None
            if target_epoch != previous_epoch or target in ("off", "route", "route_recalculating"):
                display = GuidedDisplay()
            previous_key, previous_epoch, previous_display_distance = key, target_epoch, new_distance
            row = {
                "route": route_name, "segment": segment, "kst": kst(t, clock), "mono_ns": t,
                "control_side": control[0].side if control else 0,
                "control_stamp": control[0].stamp if control else 0,
                "control_remaining_m": control[1] if control else None,
                "display_status": status, "display_epoch": epoch, "display_continuity_lost": lost,
                "interrupted_path": display_turns.interrupted_path,
                "display_turn_side": candidate.side if candidate else 0,
                "display_turn_stamp": candidate.stamp if candidate else 0,
                "display_turn_latest": candidate.last_seen if candidate else 0,
                "display_turn_age_s": (t - candidate.stamp) / S if candidate else None,
                "display_turn_remaining_m": candidate.remaining if candidate else None,
                "display_turn_last_offset_m": candidate.last_offset if candidate else None,
                "card_connectable": bool(candidate and candidate.connectable),
                "card_passed_at_kst": kst(display_turns.passed_at, clock) if display_turns.passed_at else "",
                "speed_m_s": speed, "fix_kind": fix_kind, "target": target, "horizon_m": horizon,
            }
            if state != previous_state:
                emit("current_card_transitions", row)
            previous_state = state
            for at, event, point, remaining in display_turns.events:
                emit("current_point_events", {
                    **row, "event": event, "point_event_kst": kst(at, clock),
                    "point_offset_m": point.last_offset, "point_side": point.side,
                    "point_stamp": point.first_seen, "point_age_s": (at - point.first_seen) / S,
                    "point_remaining_m": remaining,
                })
            if t - last_probe < interval:
                continue
            last_probe = t
            info = {"graph_decision": "", "ego_tile": "", "missing_critical_tiles": "",
                    "missing_graph_tiles": "", "approach_cutoff_m": None,
                    "deviation_filtered_candidate": False}
            outcome = target
            if target == "active":
                outcome, info = display.update_guidance(epoch, t / S, fix, target_turn, horizon, lost, tiles)
                visible = display.path if outcome not in ("route_position", "route_match", "tiles") else None
            path = visible
            projection = path.project(fix) if path and fix and math.isfinite(fix[2]) else None
            crossing_distance = crossing_ahead = crossing_relative = crosses = None
            if junction and path and not path.branch and projection:
                jx, jy = junction
                crossing = path.project((jy, jx, 0, 0), use_heading=False)
                crossing_distance = crossing.distance
                crossing_ahead = max(0, path.distances[-1] - crossing.progress)
                crossing_relative = crossing.progress - projection.progress
                crosses = crossing_distance <= 3 and crossing_ahead > 5 and crossing_relative >= 0
            counters[outcome] += 1
            emit("current_display_map", {
                **row, **info, "outcome": outcome, "connected": display.connected and path is not None,
                "stop_at_junction": lost and not display.continuity_restored,
                "path_points": len(path.points) if path else 0,
                "path_ahead_m": path.distances[-1] - projection.progress if projection else None,
                "map_turn_remaining_m": path.turn_at - projection.progress if projection and path.turn_at is not None else None,
                "map_turn_point": path.branch if path else None,
                "straight_closest_to_baseline_junction_m": crossing_distance,
                "straight_length_after_baseline_junction_m": crossing_ahead,
                "baseline_junction_ahead_of_ego_m": crossing_relative,
                "straight_crosses_baseline_junction": crosses,
                "matched_path_lonlat": json.dumps(path.points) if path and outcome in ("turn_match", "straight_match") else "",
            })
    return dict(counters)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("cache", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--tiles", type=Path, required=True)
    parser.add_argument("--interval-ms", type=int, default=250)
    parser.add_argument("--baseline-map", type=Path)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    repo = Path(__file__).resolve().parents[2]
    sums = {name: sha256((repo / name).read_bytes()).hexdigest() for name in SOURCE_FILES}
    tiles = TileMap(args.tiles)
    result, evidence = {}, defaultdict(list)
    baselines = {}
    if args.baseline_map:
        with args.baseline_map.open() as file:
            for row in csv.DictReader(file):
                if (row["geometry_result"] == "turn_match" and row["replay_remaining_m"]
                        and float(row["replay_remaining_m"]) > 150):
                    baselines.setdefault(row["route"], literal_eval(row["last_turn_junction"]))
    for route, paths in read_inputs(args.cache).items():
        result[route] = current_replay(route, read_route(paths), tiles,
                                       lambda key, row: evidence[key].append(row),
                                       args.interval_ms * 10**6, baselines.get(route))
    for key, rows in evidence.items():
        with (args.out / f"{key}.csv").open("w", newline="") as file:
            writer = csv.DictWriter(file, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
    if any(sha256((repo / name).read_bytes()).hexdigest() != checksum for name, checksum in sums.items()):
        raise SystemExit("Current Rust inputs changed while replaying; rerun with the updated sources.")
    (args.out / "current_summary.json").write_text(json.dumps({
        "source_sha256": sums, "tile_names": sorted(tiles.tiles), "interval_ms": args.interval_ms,
        "outcomes": result,
    }, indent=2) + "\n")


if __name__ == "__main__":
    main()
