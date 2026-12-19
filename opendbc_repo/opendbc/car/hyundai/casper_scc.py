"""Classify Casper EV camera-side SCC and FCA evidence before command substitution."""

from collections import deque

FRESH_NS = 50_000_000  # 50 Hz RX, tolerate one missed observation
CONFIRM_NS = 100_000_000
LOSS_LIMIT_NS = 200_000_000
WINDOW_NS = 1_000_000_000
REACQUIRE_NS = 400_000_000
STABLE_EMPTY_NS = 400_000_000  # normal no-target evidence required on both sides of an interruption
FROZEN_NS = 1_500_000_000


class CasperSccMonitor:
  def __init__(self):
    self.now = 0
    self.fca_since = None
    self.last_paired = None
    self.last_object = 0
    self.last_lead = 0
    self.counter_stamp = 0
    self.last_counter = None
    self.loss_since = None
    self.loss_limit = LOSS_LIMIT_NS
    self.losses = deque()
    self.unavailable = False
    self._reset_empty_recovery()
    self._reset_track()

  def _reset_empty_recovery(self):
    self.empty_since = None
    self.empty_loss = None
    self.empty_paired = False

  def _update_empty_recovery(self, stamp, obj, fca, ret, eligible):
    # Only retire a single, unconfirmed no-target interruption. Never clear
    # the rolling history of a tracked lead, a stale stream or a confirmed fault.
    if (not eligible or ret.stockSccFault or ret.stockFcaFaultConfirmed or ret.stockSccLeadUnavailable or
        ret.stockSccLeadFrozen or obj["ObjValid"] or fca["FCA_Status"] not in (2, 3) or fca["FCA_Failinfo"] not in (0, 3)):
      self._reset_empty_recovery()
      return

    raw = (obj["ACC_ObjStatus"], round(obj["ACC_ObjDist"] * 10), round(obj["ACC_ObjRelSpd"] * 10))
    if raw == (2, 2047, 2395):
      if self.empty_since is not None and self.loss_since == stamp:
        self.empty_loss = stamp if stamp - self.empty_since >= STABLE_EMPTY_NS else None
        self.empty_paired = False
      self.empty_since = None
      self.empty_paired |= fca["FCA_Failinfo"] == 3
    elif raw == (0, 2046, 2394):
      if ret.stockFcaFault:
        self.empty_since = None  # FCA11 can trail SCC11 by one frame
      elif self.empty_since is None:
        self.empty_since = stamp
      elif self.empty_loss is not None and stamp - self.empty_since >= STABLE_EMPTY_NS:
        if self.empty_paired and self.losses and self.losses[-1][0] == self.empty_loss:
          self.losses.pop()
        self.empty_loss = None
    else:
      self._reset_empty_recovery()

  def _reset_track(self):
    self.track = None
    self.track_since = 0
    self.frozen = False

  def _update_track(self, stamp, obj, speed, valid):
    # A stopped queue or speed-matched lead may legitimately stay constant.
    if speed < 1.0 or stamp - self.last_lead > REACQUIRE_NS:
      self._reset_track()
    if valid:
      self.last_lead = stamp
    if not valid or speed < 1.0:
      return

    key = (obj["ACC_ObjDist"], obj["ACC_ObjRelSpd"], obj["ACC_ObjLatPos"])
    if key != self.track:
      self.track = key
      self.track_since = stamp
      self.frozen = False
    elapsed = stamp - self.track_since
    # Allow brief interruptions, but require motion inconsistent with
    # the unchanged range by at least three 0.1 m distance steps.
    if elapsed >= FROZEN_NS and abs(key[1]) * elapsed * 1e-9 >= 0.3:
      self.frozen = True

  def _update_object(self, stamp, obj, speed):
    if stamp <= self.last_object:
      return
    if self.last_object and stamp - self.last_object > FRESH_NS:
      self._reset_track()
      self._reset_empty_recovery()
      self.loss_since = None
    self.last_object = stamp
    if obj["AliveCounterACC"] == self.last_counter:
      return  # repeated payload is a freshness problem, not a measured target
    self.last_counter = obj["AliveCounterACC"]
    self.counter_stamp = stamp
    valid = (obj["ACC_ObjStatus"] == 1 and obj["ObjValid"] == 1 and
             0 <= round(obj["ACC_ObjDist"] * 10) < 2046 and round(obj["ACC_ObjRelSpd"] * 10) < 2394)
    empty = obj["ACC_ObjStatus"] == 0 and not obj["ObjValid"]
    self._update_track(stamp, obj, speed, valid)

    # Integrate actual SCC11 unavailability, not the offset FCA11 edges.
    # A normal no-target packet ends an outage just as a valid track does.
    if not (valid or empty):
      if self.loss_since is None:
        self.loss_since = stamp
        self.loss_limit = CONFIRM_NS if self.last_lead and stamp - self.last_lead <= FRESH_NS else LOSS_LIMIT_NS
    elif self.loss_since is not None:
      self.losses.append((self.loss_since, stamp))
      self.loss_since = None

    cutoff = stamp - WINDOW_NS
    while self.losses and self.losses[0][1] <= cutoff:
      self.losses.popleft()
    current = stamp - self.loss_since if self.loss_since is not None else 0
    total = current + sum(end - max(begin, cutoff) for begin, end in self.losses)
    self.unavailable = current >= self.loss_limit or total >= LOSS_LIMIT_NS

  def update(self, cp, ret):
    now = cp._last_update_nanos
    if now < self.now:
      self.__init__()
    self.now = now
    fca, acc = cp.vl["FCA11"], cp.vl["SCC12"]
    ret.stockFcaFault = fca["FCA_Failinfo"] != 0 or fca["FCA_Status"] == 3
    ret.stockSccFault = acc["ACCFailInfo"] != 0 or acc["ACCMode"] == 3

    obj = cp.vl["SCC11"]  # first access registers the message on lazy parsers
    stamp = cp.ts_nanos["SCC11"]["ACC_ObjStatus"]
    self._update_object(stamp, obj, ret.vEgo)
    ret.stockSccLeadFrozen = self.frozen
    # A normal no-target frame is healthy. Even short invalid packets must
    # interrupt recovery from a confirmed track failure, independently of FCA11.
    ret.stockSccLeadInvalid = (self.loss_since is not None or not stamp or stamp != self.counter_stamp or
                               not 0 <= now - self.counter_stamp <= FRESH_NS)
    # At shutdown all camera streams can stop together. Leave that to
    # transport validity checks, while still catching a stuck SCC11 alone.
    fca_stamp = cp.ts_nanos["FCA11"]["FCA_Status"]
    acc_stamp = cp.ts_nanos["SCC12"]["ACCFailInfo"]
    camera_live = any(t > 0 and 0 <= now - t <= FRESH_NS for t in (stamp, acc_stamp, fca_stamp))
    stalled = stamp > 0 and now - self.counter_stamp >= CONFIRM_NS
    ret.stockSccLeadUnavailable = self.unavailable or (stalled and (camera_live or ret.vEgo >= 1.0))

    # A brief FCA indication does not identify an SCC controller failure.
    # Retain a separate bounded front-safety guard for a persistent fault.
    if not ret.stockFcaFault:
      self.fca_since = None
      self.last_paired = None
    elif self.fca_since is None:
      self.fca_since = fca_stamp or now
    # FCA11 can trail actual SCC11 recovery by one frame. Only recognize
    # this transition for the observed all-ones unavailable object.
    fresh = all(t > 0 and 0 <= now - t <= FRESH_NS for t in (self.counter_stamp, fca_stamp, acc_stamp))
    if (fresh and fca["FCA_Failinfo"] == 3 and obj["ACC_ObjStatus"] == 2 and
        round(obj["ACC_ObjDist"] * 10) == 2047 and round(obj["ACC_ObjRelSpd"] * 10) == 2395):
      self.last_paired = now
    warning = acc["TakeOverReq"] or acc["AEB_CmdAct"] or fca["CF_VSM_Warn"] or fca["FCA_CmdAct"] or fca["CF_VSM_DecCmdAct"]
    paired = (fresh and self.last_paired is not None and now - self.last_paired <= FRESH_NS and
              fca["FCA_Failinfo"] in (0, 3) and not warning)
    limit = LOSS_LIMIT_NS if paired else CONFIRM_NS
    ret.stockFcaFaultConfirmed = (acc["AEB_Failinfo"] != 0 or
                                  (self.fca_since is not None and now - self.fca_since >= limit))
    self._update_empty_recovery(stamp, obj, fca, ret, fresh and stamp == self.counter_stamp and not warning)
