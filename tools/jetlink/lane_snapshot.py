"""Optional exact-frame geometry for the read-only Jetson HUD observer."""

import base64
from collections import deque
import struct

# X, right boundary y and z, outer, road edge and left y. 18 points extend beyond 50 m.
POINTS = 18
WIRE = struct.Struct('<IQ4f' + str(6 * POINTS) + 'f')


def pack(model):
  left, inner, outer = model.laneLines[1], model.laneLines[2], model.laneLines[3]
  road = model.roadEdges[1]
  values = [list(a)[:POINTS] for a in (inner.x, inner.y, inner.z, outer.y, road.y, left.y)]
  if any(len(v) != POINTS for v in values) or any(list(a.x)[:POINTS] != values[0] for a in (outer, road, left)):
    return None
  return base64.b64encode(
    WIRE.pack(model.frameId, model.timestampEof, *model.laneLineProbs, *(x for v in values for x in v))
  ).decode('ascii')


class RoadPair:
  """Keep at most six model messages and three camera IDs, never an extra camera image."""

  def __init__(self, messaging):
    self.sock = messaging.sub_sock('modelV2', conflate=False)
    self.receive = messaging.recv_one_or_none
    self.models = deque(maxlen=6)
    self.pending = deque(maxlen=3)

  def update(self, cam, now):
    if cam and 0 <= now - cam['capture_time'] < 0.25:
      item = (cam['frame'], cam['capture_time'])
      if item not in self.pending:
        self.pending.append(item)
    for _ in range(8):
      event = self.receive(self.sock)
      if event is None:
        break
      if event.valid and 0 <= now - event.modelV2.timestampEof / 1e9 < 0.25:
        self.models.append(event)
    pairs = []
    for item in list(self.pending):
      fid, stamp = item
      if not 0 <= now - stamp < 0.25:
        self.pending.remove(item)
        continue
      for e in reversed(self.models):
        m = e.modelV2
        if m.frameId == fid and abs(m.timestampEof / 1e9 - stamp) < 0.001:
          data = pack(m)
          if data:
            pairs.append(data)
          self.pending.remove(item)
          break
    return pairs
