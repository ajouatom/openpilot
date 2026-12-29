"""Owner-only local navigation journal. No publishers or commands."""

import json
import math
import os
import secrets
import stat
import time
from pathlib import Path

ROOT = Path("/data/carrot-owner-tbt")
LIMIT = 2 * 1024 * 1024
FILES = 6
AGE = 2_000_000_000


def enabled(params):
  return (params.get_bool("CarrotResearchMode") and not params.get_bool("DisableLogging")
          and Path("/data/carrot-mode3-trial-v1").is_file()
          and Path("/data/carrot-local-turn-journal").is_file())


def valid_xy(lat, lon):
  return -85 <= lat <= 85 and -180 <= lon <= 180 and bool(lat or lon)


def estimates(n, now, cur, nxt):
  # Approximation only. Neither coordinates nor turn IDs from this path feed classify().
  route, v = n.route, n.vehicle
  if not cur or cur["meters"] < 0 or not (route.meta.present and v.meta.present and not v.virtualGps):
    return
  if not valid_xy(v.latitude, v.longitude) or not 2 <= len(route.polyline) <= 512:
    return
  if not all(0 <= now - k.meta.receivedMonoTimeNanos < age for k, age in ((v, AGE), (route, 120_000_000_000))):
    return
  scale = 111195.0 * math.cos(math.radians(v.latitude))
  points = []
  for pt in route.polyline:
    if not valid_xy(pt.latitude, pt.longitude):
      return
    points.append(((pt.longitude - v.longitude) * scale, (pt.latitude - v.latitude) * 111195.0))
  lines = []
  arc = 0.0
  for (x, y), (xx, yy) in zip(points, points[1:]):
    dx, dy = xx - x, yy - y
    length = math.hypot(dx, dy)
    if length < 0.05:
      continue
    t = max(0.0, min(1.0, -(x * dx + y * dy) / (length**2)))
    dist = math.hypot(x + t * dx, y + t * dy)
    lines.append((dist, arc + t * length, arc, length, x, y, dx, dy))
    arc += length
  if not lines:
    return
  miss, start, *_ = min(lines)
  if miss > 20 or any(d < miss + 4 and abs(pos - start) > 25 for d, pos, *_ in lines):
    return
  for g in (cur, nxt):
    if not g or g["point"] or g["meters"] < 0 or not 0 <= now - g["rx"] < AGE:
      continue
    target = start + cur["meters"] + (g["meters"] if g is nxt else 0)
    for _, _, offset, length, x, y, dx, dy in lines:
      if offset <= target <= offset + length:
        t = (target - offset) / length
        g["estimated_point"] = [round(v.latitude + (y + t * dy) / 111195.0, 7), round(v.longitude + (x + t * dx) / scale, 7)]
        g["route_offset_m"] = round(miss, 1)
        break


def guidance(g):
  if not g.meta.present:
    return None
  lat, lon = float(g.latitude), float(g.longitude)
  point = None
  if g.pointValid and -85 <= lat <= 85 and -180 <= lon <= 180 and (lat or lon):
    point = [lat, lon]
  return dict(seq=int(g.meta.sequence), rx=int(g.meta.receivedMonoTimeNanos), kind=int(g.turnType), meters=int(g.distanceM), point=point)


def separation(a, b):
  lat1, lon1 = map(math.radians, a["point"])
  lat2, lon2 = map(math.radians, b["point"])
  h = math.sin((lat2 - lat1) * 0.5) ** 2 + math.cos(lat1) * math.cos(lat2) * math.sin((lon2 - lon1) * 0.5) ** 2
  return 12742000 * math.asin(math.sqrt(min(1.0, h)))


def fresh(g, now):
  return bool(g and g["point"] and 0 < g["rx"] <= now and now - g["rx"] < AGE)


def classify(before, after):
  now = after["mono"]
  if not before or before["run"] != after["run"] or not 0 < now - before["mono"] < AGE:
    return "unknown"
  first, preview, current = before["current"], before["next"], after["current"]
  if not all(fresh(g, now) for g in (first, current)):
    return "unknown"
  if current["seq"] <= first["seq"] or current["rx"] <= first["rx"]:
    return "unknown"
  if first["kind"] not in (12, 16) or current["kind"] not in (12, 16):
    return "other"
  d = separation(first, current)
  if d <= 5:
    return "same"
  if not fresh(preview, now) or preview["rx"] >= current["rx"] or preview["kind"] != current["kind"]:
    return "unknown"
  if min(d, separation(first, preview)) <= 20:
    return "unknown"
  return "next_left" if separation(preview, current) <= 5 else "unknown"


class Journal:
  def __init__(self, directory=ROOT):
    self.directory = directory
    self.reset()

  def reset(self):
    self.session = self.run = self.last = self.saved = None

  def write(self, data):
    base = self.directory
    base.mkdir(mode=0o700, exist_ok=True)
    st = base.lstat()
    if not stat.S_ISDIR(st.st_mode) or st.st_uid != os.getuid() or st.st_mode & 0o077:
      raise PermissionError("private journal directory required")
    fs = os.statvfs(base)
    if fs.f_bavail * fs.f_frsize < 512 * 1024 * 1024:
      return False
    payload = (json.dumps(data, separators=(",", ":"), allow_nan=False) + "\n").encode()

    def slot(i):
      return base / f"points-{i}.jsonl"

    if slot(0).exists() and slot(0).lstat().st_size + len(payload) > LIMIT:
      for i in reversed(range(FILES - 1)):
        if slot(i).exists():
          os.replace(slot(i), slot(i + 1))
    fd = os.open(slot(0), os.O_APPEND | os.O_WRONLY | os.O_CREAT | os.O_NOFOLLOW | os.O_NONBLOCK, 0o600)
    try:
      st = os.fstat(fd)
      if not stat.S_ISREG(st.st_mode) or st.st_nlink != 1 or st.st_uid != os.getuid() or st.st_mode & 0o077:
        raise PermissionError("private journal file required")
      if os.write(fd, payload) != len(payload):
        raise OSError("incomplete record")
    finally:
      os.close(fd)
    return True

  def update(self, n, now, actual):
    status = n.navigationStatus
    if not (
      n.schemaVersion == 1
      and status.meta.present
      and status.guidanceActive
      and not status.offRoute
      and 0 <= now - n.publishMonoTimeNanos < AGE
    ):
      self.reset()
      return
    connected = bool(n.connected and n.sessionId)
    if not connected or not self.session or n.sessionId != self.session:
      self.reset()
      self.session = n.sessionId if connected else None
      self.run = secrets.token_hex(6)
    cur, nxt = guidance(n.guidanceCurrent), guidance(n.guidanceNext)
    if not cur and not nxt:
      self.last = None
      return
    row = dict(connected=connected, mono=now, run=self.run, current=cur, next=nxt, actual=actual)
    last = self.last
    if last and last["current"] and cur and (last["current"]["seq"] > cur["seq"] or last["current"]["rx"] > cur["rx"]):
      self.reset()
      return
    row["transition"] = classify(last, row)
    self.last = row
    # Store a transition and any change of physical state immediately. Bound repeats.
    key = (tuple((v["kind"], v["point"]) if v else None for v in (cur, nxt)), actual)
    if self.saved and key == self.saved[0] and now - self.saved[1] < 500_000_000:
      return
    estimates(n, now, cur, nxt)
    if self.write(row):
      self.saved = key, now
      return row["transition"]


def collect(sm, journal, e):
  now = time.monotonic_ns()

  def recent(k, deadline=300_000_000):
    return sm.valid[k] and sm.alive[k] and 0 <= now - sm.logMonoTime[k] < deadline

  if not e.valid or not 0 <= now - e.logMonoTime < AGE:
    journal.reset()
    return
  actual = {}
  if recent("carState"):
    cs = sm["carState"]
    actual.update(state=int(cs.parallaxAutoState), lamp=int(cs.blinkerLamp), left=bool(cs.leftBlinker), override=bool(cs.steeringPressed))
  if recent("controlsState"):
    actual["px_steer"] = bool(sm["controlsState"].parallaxSteeringActive)
  if recent("carControl"):
    cc = sm["carControl"]
    actual.update(px=bool(cc.actuators.parallaxActive), lat=bool(cc.latActive))
  if recent("selfdriveState"):
    actual["cue"] = int(sm["selfdriveState"].atcTurnStartMonoTime)
  if recent("carrotMan"):
    actual["external"] = bool(sm["carrotMan"].externalRouteActive)
  return journal.update(e.carrotNavi, now, actual)


def run():
  from openpilot.cereal import messaging
  from openpilot.common.params import Params

  p = Params()
  feed = messaging.sub_sock("carrotNavi", conflate=False, timeout=120)
  sm = messaging.SubMaster(["carrotMan", "carState", "controlsState", "carControl", "selfdriveState"])
  journal = Journal()
  print("[carrot_man] owner navigation journal ready", flush=True)
  while True:
    try:
      e = messaging.recv_one(feed)
      if e is None:
        continue
      sm.update(0)
      if p.get_bool("IsOnroad") and enabled(p):
        collect(sm, journal, e)
      else:
        journal.reset()
    except Exception as err:
      print("[carrot_man] owner navigation journal error", type(err).__name__, flush=True)
      journal.reset()
      time.sleep(2)
    time.sleep(0.005)
