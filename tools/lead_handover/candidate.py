"""Offline counterfactual. Input is saved frame dictionaries; no vehicle, messaging or CAN APIs."""

import math
from collections import deque


class Replay:
  """Track previously selected moving vehicles through a range jump or a lane transition."""

  def __init__(self):
    self.tracks = {}
    self.known = {}
    self.prev = None
    self.held = set()
    self.provisional = set()

  def step(self, f):
    t, v, w, blink = f['mt'], f['v'], f['w'], f['blink']
    if not math.isfinite(f["skew"]) or not f["valid"] or self.prev is None or not 0 < t - self.prev < 0.115 or abs(f['skew']) > 0.2:
      self.tracks.clear()
      self.known.clear()
      self.held.clear()
      self.provisional.clear()
    self.prev = t
    if not f["valid"] or not math.isfinite(f["skew"]) or abs(f["skew"]) > 0.2:
      return []
    one, two, cam = f['one'] or {}, f['two'] or {}, f['vis']
    main = one.get('radarTrackId', -1)
    tracks = {}
    out = []
    pending = set()
    for n, q in f['obs'].items():
      x, y, u, dp, yv, acc = q
      if not all(map(math.isfinite, q)) or not (2 < x < 90):
        continue
      h = self.tracks.get(n, deque())
      if h:
        dt = t - h[-1][0]
        p = h[-1]
        if abs(x - p[1] - (u - v) * dt) > 1.0 or abs(y - p[2]) > 0.95 or abs(u - p[3]) > 2.0:
          h.clear()
      if not h:
        self.known.pop(n, None)
      tracks[n] = h
      while h and t - h[0][0] > 1.0:
        h.popleft()
      h.append((t, x, y, u, dp, w, blink, f['steer'], main == n, cam))
      if len(h) < 4 or t - h[-4][0] < 0.1:
        continue
      if main == n and all(h[-j][8] for j in (1, 2, 3, 4)) and min(h[-j][3] for j in (1, 2, 3, 4)) > 2:
        self.known[n] = t
      if main == n or n == two.get('radarTrackId'):
        continue
      recent = [h[-j] for j in (1, 2, 3, 4)]
      if not (cam and one.get('status') and not two.get('status') and v >= 5 and 1.5 < u < v - 2 and abs(w) < 0.09 and x + max(10.0, 0.25 * x) < one['dRel']):
        continue
      if not all(math.isfinite(b) for b in cam) or abs(cam[2] - u) > 1.25:
        continue
      age = t - self.known.get(n, -100.0)
      # Only bridge a range discontinuity on an unbroken previously confirmed
      # moving track. Leave both the original primary and any occupied second slot intact.
      if (
        0 < age <= 0.4
        and (n in self.held or h[-2][8])
        and abs(w) < 0.04
        and cam[3] >= 0.6
        and cam[0] > x + 10
        and abs(cam[1] - y) < 1.5
        and all(abs(a[4]) <= 1.35 and abs(a[2]) <= 1.55 for a in recent)
      ):
        out.append(('bridge', n))
      elif (
        blink
        and age < 2.5
        and 1.55 < blink * y < 3.6
        and 1.3 < blink * dp < 3.25
        and all(a[6] == blink for a in recent)
        and all(a[7] * blink >= 3.0 and a[5] * blink > 0.008 and a[9] and abs(a[9][2] - a[3]) < 1.25 for a in recent[:3])
        and (cam[3] >= 0.35 or recent[1][9][3] >= 0.35)
      ):
        pending.add((n, blink))
        if h[-2][8] or (n, blink) in self.provisional:
          out.append(('return', n))
      elif (
        blink
        and all(a[6] == blink and a[5] * blink > 0.008 and a[7] * blink >= 3 for a in recent)
        and abs(dp) < 1.0
        and abs(y) < 1.25
        and cam[3] > 0.65
        and abs(cam[0] - x) < max(4, 0.15 * x)
        and abs(cam[1] - y) < 1
        and any(a[2] * blink > 2 and t - a[0] > 0.3 for a in h)
      ):
        out.append(('enter', n))
    self.provisional = pending
    self.held = {n for r, n in out if r == 'bridge'}
    self.known = {n: last for n, last in self.known.items() if n in tracks and t - last < 2.5}
    self.tracks = tracks
    return out


def second(f, hits, allow_preview=False):
  # Preview-only branches are never used as inputs to the default virtual planner.
  if f['two'] or not f["one"] or not f['valid'] or not f['active'] or f['brake'] or f['gas']:
    return None
  real = [(r, n) for r, n in hits if r in ('bridge', 'enter') or (allow_preview and r == 'return')]
  if len(real) != 1:
    return None
  _, n = real[0]
  x, y, u, dp, vy, acc = f['obs'][n]
  return dict(
    f['one'],
    status=True,
    radar=True,
    radarTrackId=n,
    dRel=x,
    yRel=y,
    dPath=dp,
    vLead=u,
    vLeadK=u,
    vRel=u - f['v'],
    aLead=acc,
    aLeadK=acc,
    aLeadTau=1.5,
    jLead=0.0,
    aRel=acc - f['ax'],
    vLat=vy,
    modelProb=0.0,
    cutOutTime=0.0,
    cutOutConfidence=0.0,
    fcw=False,
  )


def bounded_extra(previous, requested, interval, limit=1.5):
  """Limit only increases in supplemental braking, never the recorded base.

  A slower log tick does not earn catch-up credit. A non-braking request or
  invalid clock discards the supplemental offset without carrying a stale target.
  """
  if not all(map(math.isfinite, (previous, requested, interval, limit))) or not 0 < interval <= 0.115 or limit <= 0:
    return 0.0
  return min(0.0, max(requested, min(previous, 0.0) - limit * min(interval, 0.05)))
