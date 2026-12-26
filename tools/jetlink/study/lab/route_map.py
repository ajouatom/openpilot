"""Optional offline map observation. Never publishes vehicle messages or requests tiles."""
import base64
import ctypes
import json
import math
import os
from pathlib import Path
import signal
import sys
import time

if __name__ == '__main__':
  sys.path.insert(0, str(Path(__file__).resolve().parents[4]))
import numpy as np

from openpilot.selfdrive.navigation.renderer import mercator, EARTH_CIRCUMFERENCE
from openpilot.selfdrive.navigation.route import RouteTracker, route_coordinates
from openpilot.selfdrive.navigation.vector_tile import decode_roads
from openpilot.selfdrive.modeld.parallax import navinput as nav

ROOT = Path('/data/media/0/carrot/map_tiles')
Z = 15
N = 1 << Z
WEIGHT_SHA = '67ed24b8aad879e168e3c4919af8f2da8743ff43b28120ef947c21ecf2beaf81'


def parameters():
  import hashlib
  # Keep the observer's 38-value encoder paired with its original comparison weights.
  p = Path(__file__).with_name('parallax4213.npz')
  if hashlib.sha256(p.read_bytes()).hexdigest() != WEIGHT_SHA:
    raise ValueError('Unmatched observer')
  with np.load(p, allow_pickle=False) as weights:
    return {k:weights[k] for k in weights if k.startswith('nav.')}


def cached(name):
  path = ROOT / name
  try:
    st = path.stat()
    if not 0 < st.st_size <= 1048576 or not 0 <= time.time()-st.st_mtime < 2592000 or path.is_symlink():
      return
    return path.read_bytes()
  except OSError:
    return


class RouteMap:
  def __init__(self, fetch=cached):
    self.fetch, self.tiles, self.tracker, self.key = fetch, {}, None, None
    self.reason = 'empty'
    self.generation = 0

  def route(self, key, line):
    valid = key and 2 <= len(line) <= 4096 and np.isfinite(line).all() and np.max(abs(line[:,1])) < 85 and np.max(abs(line[:,0])) <= 180
    if valid and self.key == key and self.tracker is not None and np.array_equal(line, self.tracker.route):
      return
    self.key = key
    self.tracker = RouteTracker(line) if valid else None
    self.generation += 1

  def tile(self, x, y):
    now = time.monotonic()
    if (x,y) in self.tiles:
      until, result = self.tiles[x,y]
      if now < until:
        return result
    data = self.fetch(f'{Z}/{x}/{y}.mvt')
    out = []
    if data:
      for road in decode_roads(data):
        level = nav.road_level(road.detail)
        if level and len(road.points) >= 2 and road.extent > 0:
          out.append(((road.points.astype(float) / road.extent + [x,y]) / N, level))
    result = None
    if out:
      result = np.vstack([p for p,_ in out]), np.array([len(p) for p,_ in out]), np.array([q for _,q in out])
    if len(self.tiles) >= 12:
      self.tiles.pop(next(iter(self.tiles)))
    self.tiles[x,y] = now + (60 if out else 2), result
    return result

  def view(self, now, pos, tbt):
    tr = self.tracker
    self.reason = 'route'
    if tr is None or not pos or not tbt:
      return
    active, fix, stamp, heading, lon, lat, bearing, speed = pos
    kind, mod, m, limit, upcoming = tbt
    self.reason = 'fix'
    if not (active > 1 and heading and 0 <= now-fix < 2000000000 and 0 <= now-stamp < 500000000
            and np.isfinite([lon,lat,bearing,speed,m,limit]).all() and abs(lon)<=180 and abs(lat)<85 and 0<=speed<=180):
      return
    last = tr.progress
    s = tr.project(lon,lat)
    here = np.array([np.interp(s,tr.distance,a) for a in tr.route.T])
    meters = EARTH_CIRCUMFERENCE*math.cos(math.radians(here[1]))
    origin = mercator(here[None])[0]
    scale = np.array([meters,-meters])
    line = (mercator(tr.route)-origin)*scale
    distances = nav.along(line)
    at = np.interp(s,tr.distance,distances)
    a,b = nav.at(line,distances,np.clip([at-10,at+10],0,distances[-1]))
    direction = math.degrees(math.atan2(*(b-a)))
    off = np.linalg.norm((mercator(np.array([[lon,lat]]))[0]-origin)*scale)
    if off > 15 or (speed > 10.8 and abs((direction-bearing+180)%360-180)>60) or at>=distances[-1]:
      tr.progress = last
      self.reason = 'offroute'
      return
    self.reason = 'instruction'
    move = nav.mapbox_kind(kind,mod)
    if move is None or not 0 <= m <= 1000 or at+m>distances[-1]+1:
      return
    # Current TBT distance is relative to the vehicle, not a route vertex ID.
    changes = [(min(at+m,distances[-1]), *move)]
    if len(upcoming)>1 and (kind,mod)==tuple(upcoming[0][:2]):
      next_kind,next_mod,d = upcoming[1]
      change = nav.mapbox_kind(next_kind,next_mod)
      if change and m+1 < d <= min(1000,distances[-1]-at):
        changes.append((at+d,*change))
    self.reason = 'tiles'
    lo,hi = np.floor((origin+np.array([[-1], [1]])*700/meters)*N).astype(int)
    parts = [self.tile(x,y) for x in range(lo[0],hi[0]+1) for y in range(lo[1],hi[1]+1)]
    actual = [p for p in parts if p is not None]
    if not actual or self.tile(*np.floor(origin*N).astype(int)) is None:
      return
    xy = (np.vstack([p[0] for p in actual])-origin)*scale
    if len(xy)>200000:
      return
    roads = xy, np.r_[0,np.cumsum(np.concatenate([p[1] for p in actual]))], np.concatenate([p[2] for p in actual])
    image = nav.nav_input(line,at,changes,roads,limit*3.6)
    if image is None or not image[0][0,183:202,119:138].any() or not image[0][1].any():
      return
    self.reason = 'ok'
    return image


def main(path):
  from openpilot.cereal import messaging
  from openpilot.common.params import Params
  from tools.jetlink.study.lab.summary import opted_in
  ctypes.CDLL(None).prctl(1,signal.SIGTERM,0,0,0)
  if os.getppid() == 1:
    return
  os.umask(0o077)
  os.nice(16)
  params = Params()
  sm = messaging.SubMaster(['carrotMan','navRoute','navInstructionCarrot','carState'])
  r = RouteMap()
  w = parameters()
  tmp = path.with_suffix('.map-tmp')
  next_step = 0.
  try:
    while opted_in(params):
      sm.update(100)
      now = time.monotonic()
      try:
        if sm.updated['navRoute']:
          route = sm['navRoute']
          prev = r.generation
          r.route(route.carrotRouteId if sm.valid['navRoute'] else 0,route_coordinates(route))
          if prev != r.generation:
            path.unlink(missing_ok=True)
            next_step = 0.
        c, cs, a = sm['carrotMan'], sm['carState'], sm['navInstructionCarrot']
        valid = all(sm.valid[k] and 0 <= now-sm.logMonoTime[k]*1e-9 < limit for k,limit in
                    [('carrotMan',.5),('navRoute',3.),('navInstructionCarrot',1.),('carState',.25)])
        if not (valid and str(cs.gearShifter)=='drive' and cs.canValid and 1 <= cs.vEgo <= 10
                and r.tracker is not None and c.activeCarrot > 1 and c.positionHeadingValid
                and nav.mapbox_kind(str(a.maneuverType),str(a.maneuverModifier))):
          path.unlink(missing_ok=True)
          time.sleep(.08)
          continue
        if now < next_step:
          time.sleep(min(.04,next_step-now))
          continue
        next_step = now+.24
        stamp = time.monotonic_ns()
        made = r.view(stamp, (c.activeCarrot,c.positionFixMonoTime,c.positionMonoTime,c.positionHeadingValid,c.xPosLon,
                             c.xPosLat,c.xPosAngle,c.xPosSpeed),
                      (str(a.maneuverType),str(a.maneuverModifier),a.maneuverDistance,a.speedLimit,
                       [(str(q.type),str(q.modifier),q.distance) for q in list(a.allManeuvers)[:2]]))
        if made is None:
          path.unlink(missing_ok=True)
          continue
        x = nav.encode(w,*made)
        cost = (time.monotonic_ns()-stamp)/1e6
        if cost >= 180 or x.shape != (192,) or not np.isfinite(x).all() or not opted_in(params):
          path.unlink(missing_ok=True)
          continue
        tmp.write_text(json.dumps([stamp,round(cost,3),base64.b64encode(x.astype('<f4').tobytes()).decode()],separators=(',',':')))
        os.replace(tmp,path)
      except Exception:
        path.unlink(missing_ok=True)
        time.sleep(.25)
  finally:
    path.unlink(missing_ok=True)
    tmp.unlink(missing_ok=True)


if __name__ == '__main__':
  main(Path(sys.argv[1]))
