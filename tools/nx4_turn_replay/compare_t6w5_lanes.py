"""Compare diagnostic T6w5 lane logits with raw StripNet evidence on a single drive.

Run with python3 tools/nx4_turn_replay/compare_t6w5_lanes.py LOGS [--route DRIVE].
The tentative head interpretation follows drivingd/noo_aux.rs. Agreement with a
second model is neither labelled accuracy nor permission to use it for control.
No frames, coordinates, timestamps or device identifiers are exported.
"""
import argparse
from bisect import bisect_right
from collections import Counter, defaultdict
from dataclasses import dataclass
import json
import math
from pathlib import Path


@dataclass(frozen=True)
class Frame:
  time: int
  generation: str
  active: bool
  steady: bool
  logits: tuple


def predict(values, side):
  """Abstain on ambiguous type, uncertain colour or a possible blue marking."""
  solid, dashed = values[2 * side:2 * side + 2]
  threshold = math.log(0.6 / 0.4)
  line = None
  if solid >= threshold and dashed <= -threshold:
    line = "solid"
  elif dashed >= threshold and solid <= -threshold:
    line = "dashed"
  yellow = values[4 + side]
  color = None
  if values[6] <= -threshold and abs(yellow) >= threshold:
    color = "yellow" if yellow > 0 else "white"
  return line, color


def matches(frame, packet, sent):
  # Frame selection in the producer checks both frame ID and camera EOF.
  # Camera EOF in modelV2 is BOOTTIME. The packet has already converted it.
  camera = packet.get("cameraMonoTimeNanos")
  timing = packet.get("timing")
  if not isinstance(timing, dict):
    return False
  return (frame is not None and frame.active and packet.get("mode") == "stripnet"
          and packet.get("publishMonoTimeNanos") == sent and isinstance(camera, int)
          and 0 < camera <= frame.time <= sent <= camera + 500_000_000
          and timing.get("frameMatch") == "exact" and timing.get("frameOffsetMs") == 0)


def reference(entry):
  raw = entry.get("raw") if isinstance(entry, dict) else None
  if not isinstance(raw, dict):
    return None
  if raw.get("reason") != "strip_model" or raw.get("double") or raw.get("blue"):
    return None
  if raw.get("type") not in ("solid", "dashed") or raw.get("color") not in ("white", "yellow"):
    return None
  if not all(isinstance(raw.get(k), (int, float)) and 0.85 <= raw[k] <= 1
             for k in ("typeConfidence", "colorConfidence")):
    return None
  return raw["type"], raw["color"]


def compare(frames, packets, cars):
  counts = Counter(models=len(frames), ccnc=len(packets), exact_active=0, logged=0)
  matrices = defaultdict(Counter)
  seen = set()
  cars.sort()
  times = [t for t, _ in cars]
  session = sorted((f.time, f.generation if f.active else "") for f in frames.values() if f)
  session_times = [t for t, _ in session]
  for sent, packet in packets:
    fid = packet.get("frameId")
    frame = frames.get(fid) if type(fid) is int else None
    if not matches(frame, packet, sent):
      counts["not_exact_active"] += 1
      continue
    if session[bisect_right(session_times, sent) - 1][1] != frame.generation:
      counts["session_changed"] += 1
      continue
    if fid in seen:
      counts["duplicate"] += 1
      continue
    seen.add(fid)
    counts["exact_active"] += 1
    available = len(frame.logits) == 7 and all(math.isfinite(x) for x in frame.logits)
    counts["logged" if available else "missing_logits"] += 1
    camera = packet["cameraMonoTimeNanos"]
    i = bisect_right(times, camera) - 1
    if i < 0 or camera - times[i] > 150_000_000 or not cars[i][1] or not frame.steady:
      counts["not_steady_moving"] += 1
      continue
    refs = [reference(packet.get(name, {})) for name in ("left", "right")]
    if all(r and r[1] == "yellow" for r in refs):
      counts["both_yellow"] += 1
      continue
    for side, name in enumerate(("left", "right")):
      if refs[side] is None:
        counts[name + "_no_reference"] += 1
        continue
      counts[name + "_reference"] += 1
      if available:
        predicted = predict(frame.logits, side)
        for key, ref, guess in zip(("type", "color"), refs[side], predicted):
          matrices[name + "_" + key][ref, guess or "unknown"] += 1
  result = {}
  for key, matrix in matrices.items():
    n = sum(v for (_, pred), v in matrix.items() if pred != "unknown")
    agree = sum(v for (ref, pred), v in matrix.items() if ref == pred)
    result[key] = {"compared": n, "agreement": agree / n if n else None,
                   "coverage": n / sum(matrix.values()),
                   "ccnc_to_t6w5": {"/".join(k): v for k, v in matrix.items()}}
  return {"counts": dict(counts), "agreement_only": result}


def read(events):
  frames, packets, cars = {}, [], []
  for e in events:
    kind, t = e.which(), int(e.logMonoTime)
    if kind == "carState":
      c = e.carState
      cars.append((t, e.valid and c.canValid and str(c.gearShifter) == "drive" and
                   3 <= c.vEgo < 100 and not (c.leftBlinker or c.rightBlinker)))
    elif kind == "modelV2":
      m = e.modelV2
      j, fid = m.jetlink, m.frameId
      active = (e.valid and j.frameId == fid and str(j.source) == "jetlink" and
                j.phase == "ACTIVE" and j.validated and not j.lossLatched and bool(j.generation))
      frames[fid] = None if fid in frames else Frame(t, str(j.generation), active,
                                                     str(m.meta.laneChangeState) == "off", tuple(j.t6w5LaneLogits))
    elif kind == "customReservedRawData2" and e.valid:
      try:
        p = json.loads(e.customReservedRawData2)
      except (ValueError, UnicodeError):
        continue
      if isinstance(p, dict) and p.get("type") == "ccncLaneMarking" and p.get("version") == 1:
        packets.append((t, p))
  return compare(frames, packets, cars)


if __name__ == "__main__":
  import extract

  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("logs", type=Path)
  parser.add_argument("--route")
  args = parser.parse_args()
  extract.activate_schema(Path(__file__).resolve().parents[2])
  segments = extract.find_segments(args.logs, args.route, None)
  result = read(e for path, _, _ in segments for e in extract.events(path))
  print(json.dumps(result, sort_keys=True, indent=2))
