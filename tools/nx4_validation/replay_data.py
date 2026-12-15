"""Input and monotonic-time alignment for the NX4 offline archive."""

import csv
import gzip
import math
from bisect import bisect_left, bisect_right
from datetime import datetime, timedelta, timezone
from pathlib import Path

SECOND = 1_000_000_000
KST = timezone(timedelta(hours=9))
SOURCE_FIELDS = (
    "seg mono_ns kst source speed ego long_active gas brake ramp curve_speed "
    "curve_distance junction_type junction_side junction_distance turn_side turn_distance "
    "route_state road_allowed current_curve_speed"
).split()


def read(root, name):
    path = root / name
    opener = gzip.open if path.suffix == ".gz" else Path.open
    with opener(path, "rt", encoding="utf-8-sig", newline="") as stream:
        if name == "sources.tsv":
            for at, values in enumerate(csv.reader(stream, delimiter="\t"), 1):
                if len(values) != len(SOURCE_FIELDS):
                    raise ValueError(f"sources.tsv line {at}: expected {len(SOURCE_FIELDS)} fields")
                yield dict(zip(SOURCE_FIELDS, values))
        else:
            yield from csv.DictReader(stream)


def number(row, key):
    try:
        val = float(row.get(key, ""))
        return val if math.isfinite(val) else None
    except (ValueError, TypeError):
        return None


def integer(row, key):
    try:
        return int(row.get(key, ""))
    except (ValueError, TypeError):
        return None


def flag(row, key):
    val = str(row.get(key, "")).lower()
    if val in {"1", "true", "1.0"}:
        return True
    if val in {"0", "false", "0.0"}:
        return False
    return None


def timestamp(row):
    return int(row["mono_ns"])


class Timeline:
    def __init__(self, rows):
        self.rows = sorted(rows, key=timestamp)
        self.times = [timestamp(row) for row in self.rows]

    def window(self, start, end):
        return self.rows[bisect_left(self.times, start):bisect_right(self.times, end)]

    def before(self, now, max_age):
        index = bisect_right(self.times, now) - 1
        if index >= 0 and now - self.times[index] <= max_age:
            return self.rows[index]
        return {}


class Travel:
    """Integrate valid car speed. A gap starts a new distance origin."""

    def __init__(self, motion):
        self.motion = motion
        self.distances = []
        self.runs = []
        last = None
        run = -1
        for row in motion.rows:
            speed = number(row, "carState.vEgo")
            now = timestamp(row)
            if flag(row, "carState.valid") is not True or speed is None or speed < 0:
                self.distances.append(None)
                self.runs.append(None)
                last = None
                continue
            if last is None or now - last[0] > SECOND // 2:
                run += 1
                distance = 0.0
            else:
                distance += (speed + last[1]) / 2 * (now - last[0]) / SECOND
            self.distances.append(distance)
            self.runs.append(run)
            last = now, speed

    def at(self, now):
        times = self.motion.times
        after = bisect_left(times, now)
        if after < len(times) and times[after] == now:
            return self.runs[after], self.distances[after]
        before = after - 1
        if before < 0 or after == len(times):
            return None, None
        run = self.runs[before]
        if run is None or run != self.runs[after]:
            return None, None
        ratio = (now - times[before]) / (times[after] - times[before])
        distance = self.distances[before] + ratio * (self.distances[after] - self.distances[before])
        return run, distance

    def arrival(self, now, offset, horizon=180 * SECOND):
        run, start = self.at(now)
        if run is None:
            return None, "motion_unknown"
        if offset == 0:
            return now, "estimated"
        target = start + offset
        times = self.motion.times
        begin = bisect_right(times, now)
        for index in range(begin, min(len(times), bisect_right(times, now + horizon) + 1)):
            if self.runs[index] != run:
                return None, "motion_gap"
            if self.distances[index] >= target:
                prev_ns = now if index == begin else times[index - 1]
                prev_dist = start if index == begin else self.distances[index - 1]
                ratio = (target - prev_dist) / (self.distances[index] - prev_dist)
                arrival = prev_ns + round(ratio * (times[index] - prev_ns))
                if arrival <= now + horizon:
                    return arrival, "estimated"
        return None, "log_end" if times[-1] < now + horizon else "beyond_horizon"


def archive_time(wall_minus_mono_ns, now):
    if now is None:
        return None
    micros = (wall_minus_mono_ns + now) // 1000
    return (datetime(1970, 1, 1, tzinfo=timezone.utc) + timedelta(microseconds=micros)
            ).astimezone(KST).isoformat(timespec="milliseconds")


def write_csv(path, rows, fields=None):
    if not rows and fields is None:
        path.write_text("", encoding="utf-8")
        return
    if fields is None:
        fields = list(dict.fromkeys(key for row in rows for key in row))
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fields)
        writer.writeheader()
        writer.writerows(rows)
