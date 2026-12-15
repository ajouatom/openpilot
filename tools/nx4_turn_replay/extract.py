"""Read local Tucson rlogs and cache just CAN, car state, pose, and clock samples."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from glob import glob
from pathlib import Path
import pickle
import re
import struct
import sys


def load_wheel(pattern):
    # On the replay host these wheels are already unpacked in uv's local cache.
    for wheel in glob(str(Path.home() / ".cache/uv/archive-v0" / pattern)):
        sys.path.insert(0, str(Path(wheel).parents[2 if "/capnp/" in wheel else 1]))


load_wheel("*/capnp/lib/capnp.cpython-312-*.so")
load_wheel("*/zstandard/backend_c.cpython-312-*.so")
import capnp
import zstandard

CAN_IDS = {0x4A3, 0x4B4, 0x4B9, 0x4BF}
SECOND = 10**9


def activate_schema(repo):
    global schema
    cereal = repo / "openpilot/cereal"
    dbc = repo / "opendbc_repo/opendbc/car"
    capnp.remove_import_hook()
    schema = capnp.load(str(cereal / "log.capnp"), imports=[str(cereal), str(dbc)])


def events(path):
    with path.open("rb") as source, zstandard.ZstdDecompressor().stream_reader(source) as stream:
        tail = b""
        while block := stream.read(4 << 20):
            data = tail + block
            end = 0
            while len(data) - end >= 8:
                count = struct.unpack_from("<I", data, end)[0] + 1
                header = 4 * ((count + 2) & ~1)
                if len(data) - end < header:
                    break
                size = header + 8 * sum(struct.unpack_from(f"<{count}I", data, end + 4))
                if len(data) - end < size:
                    break
                end += size
            yield from schema.Event.read_multiple_bytes(data[:end], traversal_limit_in_words=32_000_000)
            tail = data[end:]
        if tail:
            raise ValueError(f"{path}: truncated message stream")


def segment_info(path):
    if path.name == "rlog.zst":
        parent = path.parent.name
        if "--" in parent:
            route, number = parent.rsplit("--", 1)
            if route and number.isascii() and number.isdecimal():
                return f"{path.parent.parent.name}/{route}", int(number)
        match = re.fullmatch(r"s(\d+)", parent)
        if match:
            return path.parent.parent.name, int(match[1])
    match = re.fullmatch(r"(?:rlog_|r)(\d+)\.zst", path.name)
    if match:
        return path.parents[1].name if path.parent.name == "r" else path.parent.name, int(match[1])
    return None


def find_segments(logs, selected_route, selected_segments):
    drive = None
    segments = {}
    for path in logs.rglob("*.zst"):
        info = segment_info(path)
        if not info or (selected_route is not None and info[0] != selected_route):
            continue
        if not path.is_file() or not path.stat().st_size:
            continue
        route, segment = info
        source = path.parent.parent if path.name == "rlog.zst" or path.parent.name == "r" else path.parent
        candidate = route, source
        if drive is not None and drive != candidate:
            raise ValueError("Multiple drives matched. Narrow LOGS or supply an exact --route.")
        drive = candidate
        if selected_segments and segment not in selected_segments:
            continue
        if segment in segments:
            raise ValueError(f"Multiple source files matched segment {segment}. Narrow LOGS.")
        segments[segment] = path
    if not segments:
        raise ValueError("No nonempty rlog segments matched the input selection.")
    return [(path, drive[0], segment) for segment, path in sorted(segments.items())]


def extract(job):
    path, route, segment, cache, comparison = job
    target = cache / f"{route.replace('/', '_')}_{segment}.pkl"
    rows = []
    for event in events(path):
        kind = event.which()
        t = event.logMonoTime
        valid = event.valid
        if kind == "can" and valid:
            frames = tuple(
                (frame.address, int.from_bytes(frame.dat, "little"))
                for frame in event.can
                if frame.src == 0 and frame.address in CAN_IDS and len(frame.dat) == 8
            )
            if frames:
                rows.append((t, "can", frames))
        elif kind == "carState":
            car = event.carState
            display = car.vehicleNaviDisplayRoute
            rows.append((t, "car", (
                car.vEgo, car.standstill, valid and car.canValid and not car.canTimeout,
                str(car.gearShifter) == "drive",
                car.vehicleNaviMapTurnSide, car.vehicleNaviMapTurnDistance,
                display.status, display.startMonoTime, display.turnSide, display.turnMonoTime,
                display.cityTurn, display.turnDistance, car.yawRate, str(car.gearShifter), valid,
            )))
        elif kind in ("gpsLocation", "gpsLocationExternal"):
            fix = getattr(event, kind)
            if comparison:
                rows.append((t, kind, (valid and fix.hasFix, fix.latitude, fix.longitude,
                                       fix.bearingDeg, fix.speed)))
            if valid and fix.hasFix:
                rows.append((t, "gps", (fix.latitude, fix.longitude, fix.bearingDeg, fix.speed)))
        elif kind == "carrotMan":
            fix = event.carrotMan
            if (valid and fix.positionHeadingValid and 0 <= t - fix.positionMonoTime < SECOND
                    and 0 <= t - fix.positionFixMonoTime < SECOND):
                rows.append((t, "oem", (fix.xPosLat, fix.xPosLon, fix.xPosAngle, fix.xPosSpeed / 3.6)))
            if comparison:
                rows.append((t, "carrotMan", (
                    valid, fix.positionHeadingValid or not fix.positionSource,
                    fix.positionMonoTime, fix.positionFixMonoTime,
                    fix.xPosLat, fix.xPosLon, fix.xPosAngle, fix.xPosSpeed / 3.6,
                    fix.externalRouteActive or fix.nGoPosDist > 0 or fix.nGoPosTime > 0,
                )))
        elif comparison and kind == "carrotNavi":
            rows.append((t, kind, valid and event.carrotNavi.connected))
        elif comparison and kind == "navInstructionCarrot":
            nav = event.navInstructionCarrot
            rows.append((t, kind, valid and (
                nav.maneuverType not in ("", "invalid") or nav.maneuverDistance > 0
                or nav.distanceRemaining > 0 or bool(nav.allManeuvers)
            )))
        elif comparison and kind == "navRoute":
            rows.append((t, kind, (valid, event.navRoute.carrotRouteId, len(event.navRoute.coordinates))))
        elif kind == "clocks" and event.clocks.wallTimeNanos > 10**18:
            rows.append((t, "clock", event.clocks.wallTimeNanos))
        elif kind == "livePose" and valid:
            pose = event.livePose
            if pose.angularVelocityDevice.valid:
                rows.append((t, "yaw", pose.angularVelocityDevice.z))
    with target.open("wb") as file:
        pickle.dump((route, segment, rows), file, protocol=pickle.HIGHEST_PROTOCOL)
    return route, segment, len(rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("logs", type=Path, help="Rlog directory to search recursively")
    parser.add_argument("cache", type=Path)
    parser.add_argument("--repo", type=Path, default=Path(__file__).resolve().parents[2])
    parser.add_argument("--jobs", type=int, default=4)
    parser.add_argument("--route", help="Exact route identifier within LOGS")
    parser.add_argument("--segments", nargs="+", type=int, help="Extract only these segment numbers")
    parser.add_argument("--missing-only", action="store_true")
    parser.add_argument("--comparison-inputs", action="store_true")
    args = parser.parse_args()
    try:
        segments = find_segments(args.logs, args.route, args.segments)
    except (OSError, ValueError) as error:
        parser.error(str(error))
    args.cache.mkdir(parents=True, exist_ok=True)
    jobs = []
    for path, route, segment in segments:
        target = args.cache / f"{route.replace('/', '_')}_{segment}.pkl"
        if not args.missing_only or not target.is_file():
            jobs.append((path, route, segment, args.cache, args.comparison_inputs))
    if not jobs:
        return
    failures = 0
    with ProcessPoolExecutor(args.jobs, initializer=activate_schema, initargs=(args.repo,)) as pool:
        results = [(pool.submit(extract, job), job) for job in jobs]
        for i, (result, job) in enumerate(results, 1):
            try:
                route, segment, count = result.result()
            except Exception as error:
                failures += 1
                print(f"{job[0]}: {error}", file=sys.stderr, flush=True)
                continue
            if i <= 19 or i % 25 == 0 or i == len(jobs):
                print(f"{i}/{len(jobs)} {route} seg{segment}: {count:,} rows", flush=True)
    if failures:
        raise SystemExit(f"{failures} input segment(s) failed")


if __name__ == "__main__":
    main()
