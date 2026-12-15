"""Recognize a recovered Casper EV no-target interruption on the original RX stream."""

MAX_GAP_NS = 50_000_000  # 50 Hz messages
NO_LEAD_NS = 500_000_000
MAX_INTERRUPTION_NS = 100_000_000
RECOVERY_EVIDENCE_NS = 1_000_000_000


class CasperSccRecovery:
  def __init__(self):
    self.last_ns = 0
    self._reset()

  def _reset(self):
    self.no_lead_since = None
    self.last_empty = None
    self.paired_at = None
    self.recovered_at = None

  def update(self, cp, fault):
    now = cp._last_update_nanos
    if not 0 <= now - self.last_ns <= MAX_GAP_NS:
      self._reset()
    self.last_ns = now
    for name, signal in (("FCA11", "FCA_Status"), ("SCC11", "ACC_ObjStatus"), ("SCC12", "ACCFailInfo")):
      stamp = cp.ts_nanos.get(name, {}).get(signal, 0)
      if not stamp or not 0 <= now - stamp <= MAX_GAP_NS:
        self._reset()
        return False

    fca, obj, acc = cp.vl["FCA11"], cp.vl["SCC11"], cp.vl["SCC12"]
    if (acc["ACCFailInfo"] or acc["AEB_Failinfo"] or acc["TakeOverReq"] or fca["CF_VSM_Warn"] or
        fca["CF_VSM_DecCmdAct"] or fca["FCA_CmdAct"] or fca["FCA_Failinfo"] not in (0, 3) or fca["FCA_Status"] not in (2, 3)):
      self._reset()
      return False

    # SCC11 can precede FCA11 by a frame. Both range and relative speed must
    # make the specific transition from the no-target codes to all ones.
    status = obj["ACC_ObjStatus"]
    raw = round(obj["ACC_ObjDist"] * 10), round((obj["ACC_ObjRelSpd"] + 170) * 10)
    empty = status == 0 and not obj["ObjValid"] and raw == (2046, 4094)
    unavailable = status == 2 and raw == (2047, 4095)
    if unavailable or fault:
      self.recovered_at = None
      if (unavailable and fault and fca["FCA_Failinfo"] == 3 and self.paired_at is None and self.last_empty is not None and
          now - self.last_empty <= MAX_GAP_NS):
        self.paired_at = now
      self.no_lead_since = None
      if not (unavailable or empty):
        self._reset()
    elif empty:
      if self.no_lead_since is None:
        self.no_lead_since = now
      if self.paired_at is not None and now - self.paired_at < MAX_INTERRUPTION_NS:
        self.recovered_at = now
      self.paired_at = None
      self.last_empty = now if now - self.no_lead_since >= NO_LEAD_NS else None
    elif status == 1 and obj["ObjValid"] and raw[0] < 2046 and raw[1] < 4094:
      # A newly acquired lead is allowed only after returning to no-target.
      self.no_lead_since = None
      self.last_empty = None
      self.paired_at = None
    else:
      self._reset()
    return self.recovered_at is not None and now - self.recovered_at < RECOVERY_EVIDENCE_NS
