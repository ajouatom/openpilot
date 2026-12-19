"""Escalate current controller errors; historical counters alone are not faults."""

from collections import deque
import math

from openpilot.cereal import log

EventName = log.OnroadEvent.EventName

CAN_CONFIRM_S = 0.5
CAN_ERROR_RATE = 100.0
CAN_SAMPLE_GAP_S = 0.5
RECOVERY_S = 2.0
SCC_WINDOW_S = 1.0
SCC_CONFIRM_S = 0.10
SCC_TRANSIENT_RECOVERY_S = 0.4
SCC_MAX_FAULT_S = 0.20  # hard rolling limit, including recovered interruptions


class _ConfirmedFault:
  """Keep an already qualified cause active until its own input has recovered."""
  def __init__(self):
    self.active = False
    self.good_since = None

  def update(self, confirmed, now, *, hold=False):
    if confirmed:
      self.active = True
    if confirmed or hold:
      self.good_since = None
    elif self.active:
      if self.good_since is None:
        self.good_since = now
      elif now - self.good_since >= RECOVERY_S:
        self.active = False
        self.good_since = None


class VehicleFaultMonitor:
  def __init__(self, car_fingerprint=None):
    self.casper_ev = car_fingerprint == 'HYUNDAI_CASPER_EV'
    self.fca = _ConfirmedFault()
    self.lead_unavailable = _ConfirmedFault()
    self.lead_frozen = _ConfirmedFault()
    self.previous = {}
    self.can_since = {}
    self.can_last_bad = None
    self.can_good_since = None
    self.can_fault = False
    self.scc_samples = deque()
    self.scc_last_time = None
    self.scc_recovered_until = -math.inf
    self.scc_pair_active = False
    self.scc_recovery_since = None
    self.scc_good_since = None
    self.scc_fault = False

  def update_pandas(self, pandas, sample_time, *, valid):
    if not valid or not math.isfinite(sample_time):
      self.can_good_since = None
      self.can_since.clear()
      return self.can_fault
    growing = False
    confirmed = False
    fresh = False
    healthy = bool(pandas)
    keys = set()
    for index, panda in enumerate(pandas):
      faults = {str(f) for f in panda.faults}
      for bus in range(3):
        key = (index, bus)
        keys.add(key)
        state = getattr(panda, f'canState{bus}')
        healthy &= not (state.errorPassive or state.busOff)
        count = state.totalErrorCnt
        previous = self.previous.get(key)
        if previous is not None and sample_time <= previous[0]:
          continue
        fresh = True
        self.previous[key] = (sample_time, count, panda.uptime)
        dt = sample_time - previous[0] if previous is not None else 0.0
        if previous is None or dt > CAN_SAMPLE_GAP_S or panda.uptime < previous[2] or count < previous[1]:
          self.can_good_since = None
        current = (
          previous is not None
          and 0 < dt <= CAN_SAMPLE_GAP_S
          and panda.uptime >= previous[2]
          and count >= previous[1]
          and (count - previous[1]) / dt >= CAN_ERROR_RATE
          and (state.errorPassive or state.busOff)
          and f'interruptRateCan{bus + 1}' in faults
        )
        if current:
          growing = True
          since = self.can_since.setdefault(key, previous[0])
          confirmed |= sample_time - since >= CAN_CONFIRM_S
        else:
          self.can_since.pop(key, None)
    for key in set(self.previous) - keys:
      self.previous.pop(key, None)
      self.can_since.pop(key, None)
    if fresh:
      if growing:
        self.can_last_bad = sample_time
        self.can_good_since = None
      elif not healthy:
        self.can_good_since = None
      elif self.can_good_since is None:
        self.can_good_since = sample_time
      if confirmed:
        self.can_fault = True
      elif self.can_fault and self.can_good_since is not None and sample_time - self.can_good_since >= RECOVERY_S:
        self.can_fault = False
    return self.can_fault

  def _reset_scc_evidence(self):
    # Losing the stream during a provisional recovery cannot erase a fault
    # which already crossed the normal threshold.
    if self.scc_pair_active and self._pending_scc_duration() >= SCC_CONFIRM_S - 1e-9:
      self.scc_fault = True
    self.scc_pair_active = False
    self.scc_recovery_since = None
    self.scc_good_since = None
    self.scc_samples.clear()

  def _pending_scc_duration(self):
    return sum(duration for t, duration in self.scc_samples if t > self.scc_recovered_until)

  def add_front_events(self, cs, events):
    now = cs.radarInput.receiveMonoTime * 1e-9
    valid = cs.canValid and not cs.canTimeout and math.isfinite(now)
    previous = self.scc_last_time
    if self.update_scc(cs.stockSccFault, now, valid=valid, no_lead_recovery=cs.stockSccNoLeadRecovery,
                       no_lead_interruption=cs.stockSccNoLeadInterruption):
      events.add(EventName.stockSccFault)
    if not self.casper_ev:
      return

    # The camera monitor already qualifies these inputs. Never feed them to
    # the SCC12 confirmation window or let one cause hold another's recovery.
    if not valid or (previous is not None and now - previous > CAN_SAMPLE_GAP_S):
      self.fca.good_since = self.lead_unavailable.good_since = self.lead_frozen.good_since = None
    if valid and (previous is None or now > previous):
      self.fca.update(cs.stockFcaFaultConfirmed, now, hold=cs.stockFcaFault)
      self.lead_unavailable.update(cs.stockSccLeadUnavailable, now, hold=cs.stockSccLeadInvalid)
      self.lead_frozen.update(cs.stockSccLeadFrozen, now, hold=cs.stockSccLeadInvalid)
    if self.fca.active:
      events.add(EventName.stockFcaFault)
    if self.lead_unavailable.active:
      events.add(EventName.stockSccLeadUnavailable)
    if self.lead_frozen.active:
      events.add(EventName.stockSccLeadFrozen)

  def update_scc(self, fault, sample_time, *, valid, no_lead_recovery=False, no_lead_interruption=False):
    if not valid or not math.isfinite(sample_time):
      self._reset_scc_evidence()
      return self.scc_fault
    previous = self.scc_last_time
    if previous is not None and sample_time <= previous:
      return self.scc_fault
    self.scc_last_time = sample_time
    dt = sample_time - previous if previous is not None else 0.0
    if dt > CAN_SAMPLE_GAP_S:
      self._reset_scc_evidence()
      dt = 0.0
    while self.scc_samples and sample_time - self.scc_samples[0][0] > SCC_WINDOW_S:
      self.scc_samples.popleft()
    pending = bool(self.scc_samples and self.scc_samples[-1][0] > self.scc_recovered_until)
    if fault:
      # Only an isolated, continuously qualified interruption can wait for
      # its outcome. A second fault before recovery uses normal confirmation.
      continuous = self.scc_pair_active and self.scc_good_since is None
      self.scc_pair_active = no_lead_interruption and 0 < dt <= 0.05 and (not pending or continuous)
      self.scc_samples.append((sample_time, min(dt, 0.05)))
      self.scc_good_since = None
    else:
      self.scc_pair_active &= no_lead_recovery and 0 < dt <= 0.05
      if self.scc_good_since is None:
        self.scc_good_since = sample_time
    if fault or not no_lead_recovery or self.scc_fault or not pending:
      self.scc_recovery_since = None
    elif self.scc_recovery_since is None or dt <= 0 or dt > 0.05:
      self.scc_recovery_since = sample_time
    elif sample_time - self.scc_recovery_since >= SCC_TRANSIENT_RECOVERY_S:
      # Separate recovered no-target interruptions only before confirmation.
      # Confirmed failures always require the full healthy recovery interval.
      self.scc_recovered_until = sample_time
      self.scc_pair_active = False
    total = sum(duration for _, duration in self.scc_samples)
    if total >= SCC_MAX_FAULT_S - 1e-9 or (not self.scc_pair_active and self._pending_scc_duration() >= SCC_CONFIRM_S - 1e-9):
      self.scc_fault = True
    elif self.scc_fault and self.scc_good_since is not None and sample_time - self.scc_good_since >= RECOVERY_S:
      self.scc_fault = False
    return self.scc_fault


def inhibit_faulted_controls(control, events):
  """AlwaysLateral must not bypass a confirmed vehicle-controller failure."""
  faults = ('pandaCanFault', 'stockSccFault', 'stockFcaFault', 'stockSccLeadUnavailable', 'stockSccLeadFrozen')
  if any(str(event.name) in faults for event in events):
    control.enabled = control.latActive = control.longActive = False
