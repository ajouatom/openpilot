"""Carnival 5W stock navigation. Receive-only, isolated from control profiles."""
from collections import deque

DBC_5W = "hyundai_canfd_carnival_5w"
SHORT, EVENT, STATUS = 0x4AF, 0x4B2, 0x4DF
ADDRESSES_5W = (SHORT, EVENT, STATUS)
STANDARD_PROFILES = (0x4BE, 0x4B8, 0x4BA, 0x4B7, 0x4B0, 0x4BF, 0x4B9, 0x4B5, 0x4DE)
LIVE_STATUS = bytes.fromhex("0000080000000000")
# Only event codes observed on this variant, with the same encoding as 4BE.
PREVIEW_KPH = {6: 0, 0x71: 30, 0xB1: 50, 0xD1: 60}


class CarnivalNavi:
  def __init__(self):
    self.last_rx = {}
    self.pending = {}
    self.accepted = {}
    self.last_profile = 0
    self.events = deque(maxlen=32)

  def _receive(self, cp, address, now, odom):
    stamp = cp.ts_nanos[address]["PROFILE"]
    if stamp <= self.last_rx.get(address, 0) or not 0 <= now - stamp <= 120_000_000:
      return
    self.last_rx[address] = stamp
    v = cp.vl[address]
    profile, seq, offset = int(v["PROFILE"]), int(v["SEQUENCE"]), int(v["OFFSET"])
    if offset > 2000 or seq > 3:
      return
    if address == SHORT:
      if v["FORMAT"] != 4 or v["HEADER"] != 0xC0 or profile not in (1, 16):
        return
      if profile == 1 and (v["VALUE_1"] or int(v["VALUE_0"]) & 1):
        return
    elif v["FORMAT"] != 5 or profile != 16 or v["VALUE"] not in PREVIEW_KPH:
      return

    # Each update is sent three times ~40 ms apart. Require two distinct
    # receipts. A frozen sequence must not advance the horizon or renew it.
    key = (address, profile)
    data = cp.dat[address]
    prev, first = self.pending.get(key, (None, 0))
    if data != prev or stamp - first > 120_000_000:
      self.pending[key] = (data, stamp)
      return
    if stamp - first < 15_000_000 or self.accepted.get(key) == seq:
      return
    self.accepted[key] = seq
    self.last_profile = stamp
    if address == EVENT:
      if offset == 0:
        self.events.clear()
      else:
        self.events.append((odom + offset, PREVIEW_KPH[v["VALUE"]]))

  def update(self, cp, odom, mode):
    # The 5 Hz word is shared with other cars. It is only a freshness
    # condition, never evidence of a calculated route or a turn.
    now = cp._last_update_nanos
    status = cp.ts_nanos[STATUS]["STATUS"]
    live = cp.dat.get(STATUS) == LIVE_STATUS and 0 <= now - status <= 1_000_000_000
    if not live or (self.last_profile and not 0 <= now - self.last_profile <= 60_000_000_000):
      self.pending.clear()
      self.accepted.clear()
      self.last_profile = 0
      self.events.clear()
      if not live:
        return False, ""

    for address in (SHORT, EVENT):
      self._receive(cp, address, now, odom)
    if not self.last_profile:
      return False, ""

    # Do not feed these estimates to speedBumpDistance, speedLimitDistance,
    # trajectory or ATC. Route-required modes cannot use an unconfirmed path.
    hints = []
    if self.events and mode in (1, 2):
      for camera in (False, True):
        if mode == 2 and not camera:
          continue
        nearest = min((e for e in self.events if e[0] > odom and bool(e[1]) == camera), default=None)
        if nearest:
          target, speed = nearest
          label = f"CAM {speed}" if camera else "BUMP"
          hints.append(f"{label}? ~{max(1, round(target - odom))}m")
    return True, "5W " + " / ".join(hints) if hints else ""
