from types import SimpleNamespace as NS

import pytest

from openpilot.cereal import car, log
from openpilot.selfdrive.selfdrived.vehicle_faults import VehicleFaultMonitor, inhibit_faulted_controls
from openpilot.selfdrive.selfdrived.tests.test_model_startup_events import Events, state_machine


def panda(count=0, *, passive=True, fault=True, uptime=10):
  p = log.PandaState.new_message()
  p.uptime = uptime
  p.faults = ['interruptRateCan2'] if fault else []
  p.canState1.errorPassive = passive
  p.canState1.totalErrorCnt = count
  return p


def test_current_can_error_storm_blocks_after_confirmation_and_requires_healthy_recovery():
  monitor = VehicleFaultMonitor()
  for i in range(6):
    assert monitor.update_pandas([panda(i * 1000)], 10 + i * 0.1, valid=True) == (i == 5)
  # Repeated reads cannot add confirmation or advance recovery.
  for _ in range(100):
    assert monitor.update_pandas([panda(5000)], 10.5, valid=True)
  assert monitor.update_pandas([panda(5000, passive=False)], 20, valid=True)
  for i in range(1, 20):
    assert monitor.update_pandas([panda(5000, passive=False)], 20 + i * 0.1, valid=True)
  assert not monitor.update_pandas([panda(5000, passive=False)], 22.1, valid=True)


def test_passive_bus_does_not_recover_just_because_counter_stops():
  m = VehicleFaultMonitor()
  for i in range(7):
    m.update_pandas([panda(i * 1000)], 1 + i * .1, valid=True)
  for i in range(40):
    assert m.update_pandas([panda(6000)], 2 + i * .1, valid=True)


@pytest.mark.parametrize('passive,fault,increment', [(False, True, 1000), (True, False, 1000), (True, True, 0), (True, True, 1)])
def test_historical_fault_or_small_counter_growth_does_not_disable(passive, fault, increment):
  monitor = VehicleFaultMonitor()
  for i in range(30):
    assert not monitor.update_pandas([panda(5000000 + i * increment, passive=passive, fault=fault)], 10 + i * 0.1, valid=True)


def test_counter_reset_and_sample_gap_cannot_complete_confirmation():
  m = VehicleFaultMonitor()
  for t, c in [(1.0, 100), (1.1, 1100), (1.2, 2100), (1.3, 0), (1.4, 1000), (2.0, 2000), (2.1, 3000)]:
    assert not m.update_pandas([panda(c)], t, valid=True)


def test_invalid_stream_does_not_clear_confirmed_fault():
  m = VehicleFaultMonitor()
  for i in range(7):
    m.update_pandas([panda(i * 1000)], 1 + i * 0.1, valid=True)
  assert m.can_fault
  assert m.update_pandas([], 100.0, valid=False)
  assert m.update_pandas([panda(6000)], 101.0, valid=True)


def test_short_scc_fault_is_not_accumulated_forever_but_recurring_fault_is():
  m = VehicleFaultMonitor()
  for i in range(150):
    assert not m.update_scc(i < 6, 1 + i * 0.01, valid=True)
  m = VehicleFaultMonitor()
  for i in range(70):
    m.update_scc(i < 6 or 60 <= i < 66, 1 + i * 0.01, valid=True)
  assert m.scc_fault
  assert m.update_scc(False, 20.0, valid=True)  # a missing interval is not recovery
  for i in range(1, 210):
    m.update_scc(False, 20 + i * 0.01, valid=True)
  assert not m.scc_fault


@pytest.mark.parametrize('case', ['recovered', 'unverified', 'short', 'interrupted', 'missing'])
def test_only_continuous_no_lead_recovery_separates_short_faults(case):
  m = VehicleFaultMonitor()
  second = 44 if case == 'short' else 68
  for i in range(second + 8):
    if case == 'missing' and 24 <= i <= 34:
      continue
    recovered = case != 'unverified' and not (case == 'interrupted' and i == 30)
    m.update_scc(i < 6 or i >= second, 1 + i * .01, valid=True, no_lead_recovery=recovered)
  assert m.scc_fault == (case != 'recovered')


def test_no_lead_recovery_never_suppresses_continuous_fault_or_shortens_confirmed_latch():
  m = VehicleFaultMonitor()
  for i in range(11):
    assert m.update_scc(True, 1 + i * .01, valid=True, no_lead_recovery=True) == (i == 10)
  for i in range(200):
    assert m.update_scc(False, 1.11 + i * .01, valid=True, no_lead_recovery=True)
  assert not m.update_scc(False, 3.12, valid=True, no_lead_recovery=True)


def test_casper_recovered_evidence_is_opt_in_and_survives_serialization():
  cs = car.CarState.new_message()
  assert not cs.stockSccNoLeadRecovery
  assert not cs.stockSccNoLeadInterruption
  cs.stockSccNoLeadRecovery = True
  with car.CarState.from_bytes(cs.to_bytes()) as read:
    assert read.stockSccNoLeadRecovery
    assert not read.stockSccFault


@pytest.mark.parametrize('bursts', [[(100, 114), (220, 230)], [(100, 116)], [(100, 108), (156, 164)]])
def test_isolated_empty_track_interruptions_with_verified_recovery(bursts):
  m = VehicleFaultMonitor()
  for i in range(300):
    fault = any(start <= i < end for start, end in bursts)
    assert not m.update_scc(fault, i * .01, valid=True, no_lead_interruption=fault, no_lead_recovery=not fault)


@pytest.mark.parametrize('loss', ['stale', 'invalid', 'gap', 'recurrence', 'lost_recovery'])
def test_interrupted_or_unverified_recovery_restores_normal_confirmation(loss):
  m = VehicleFaultMonitor()
  for i in range(13):
    assert not m.update_scc(i > 0, 1 + i * .01, valid=True, no_lead_interruption=True)
  if loss == 'recurrence':
    assert not m.update_scc(False, 1.13, valid=True, no_lead_recovery=True)
    assert m.update_scc(True, 1.14, valid=True, no_lead_interruption=True)
  else:
    assert m.update_scc(loss == 'stale', 2.0 if loss == 'gap' else 1.13, valid=loss != 'invalid')


@pytest.mark.parametrize('recovered', [True, False])
def test_rolling_limit_includes_previously_recovered_time(recovered):
  m = VehicleFaultMonitor()
  for i in range(91):
    fault = (1 <= i <= 12 or 61 <= i <= 68) if recovered else 1 <= i <= 20
    confirmed = m.update_scc(fault, 1 + i * .01, valid=True, no_lead_interruption=fault, no_lead_recovery=not fault)
    assert confirmed == (i >= (68 if recovered else 20))


def front_events(m, ms, *, valid=True, **signals):
  cs = car.CarState.new_message(canValid=valid, **signals)
  cs.radarInput.receiveMonoTime = 1_000_000_000 + ms * 1_000_000
  events = set()
  m.add_front_events(cs, events)
  return events


def test_casper_fca_recovery_is_independent_of_controller_fault():
  m = VehicleFaultMonitor('HYUNDAI_CASPER_EV')
  assert not front_events(m, 0, stockFcaFault=True)
  assert not front_events(m, 0, stockFcaFaultConfirmed=True)  # duplicate
  assert not front_events(m, 10, valid=False, stockFcaFaultConfirmed=True)
  fca = {log.OnroadEvent.EventName.stockFcaFault}
  assert front_events(m, 20, stockFcaFaultConfirmed=True) == fca
  for ms in range(30, 2540, 10):
    assert front_events(m, ms, stockFcaFault=ms % 600 == 0) == fca
  assert front_events(m, 2600, valid=False) == fca
  for ms in range(2610, 4610, 10):
    assert front_events(m, ms) == fca
  assert not front_events(m, 4620)


def test_casper_scc_and_fca_have_separate_confirmation_and_release():
  m = VehicleFaultMonitor('HYUNDAI_CASPER_EV')
  scc, fca = log.OnroadEvent.EventName.stockSccFault, log.OnroadEvent.EventName.stockFcaFault
  assert not front_events(m, 0)
  for ms in range(10, 110, 10):
    assert front_events(m, ms, stockSccFault=True, stockFcaFaultConfirmed=True) == ({fca, scc} if ms == 100 else {fca})
  for ms in range(110, 2110, 10):
    assert front_events(m, ms, stockFcaFault=True) == {fca, scc}
  assert front_events(m, 2120, stockFcaFault=True) == {fca}


@pytest.mark.parametrize('cause', ['stockSccLeadUnavailable', 'stockSccLeadFrozen'])
def test_casper_lead_protection_does_not_require_scc_or_fca_failure(cause):
  m = VehicleFaultMonitor('HYUNDAI_CASPER_EV')
  lead = getattr(log.OnroadEvent.EventName, cause)
  assert front_events(m, 0, **{cause: True}) == {lead}
  assert front_events(m, 10, stockFcaFaultConfirmed=True) == {lead, log.OnroadEvent.EventName.stockFcaFault}
  assert front_events(m, 4000, valid=False) == {lead, log.OnroadEvent.EventName.stockFcaFault}
  assert front_events(m, 4010) == {lead, log.OnroadEvent.EventName.stockFcaFault}


@pytest.mark.parametrize('cause', ['stockSccLeadUnavailable', 'stockSccLeadFrozen'])
def test_short_scc11_dropouts_only_block_recovery_from_a_confirmed_lead_fault(cause):
  m = VehicleFaultMonitor('HYUNDAI_CASPER_EV')
  lead = getattr(log.OnroadEvent.EventName, cause)
  assert not front_events(m, 0, stockSccLeadInvalid=True)
  assert front_events(m, 10, **{cause: True}) == {lead}
  for ms in range(20, 5010, 10):
    assert front_events(m, ms, stockSccLeadInvalid=ms % 600 == 0) == {lead}
  # Only brief FCA pulses now. Those cannot hold an unrelated SCC11 event.
  for ms in range(5010, 6810, 10):
    assert front_events(m, ms, stockFcaFault=ms % 600 == 0) == {lead}
  assert not front_events(m, 6820, stockFcaFault=True)


def test_casper_only_causes_are_not_inferred_for_another_platform():
  m = VehicleFaultMonitor('HYUNDAI_CASPER')
  assert not front_events(m, 10, stockFcaFaultConfirmed=True, stockSccLeadUnavailable=True, stockSccLeadFrozen=True)


def test_explicit_controller_failure_keeps_normal_confirmation():
  m = VehicleFaultMonitor()
  assert not m.update_scc(False, 1, valid=True)
  for i in range(1, 11):
    assert m.update_scc(True, 1 + i * .01, valid=True) == (i == 10)


@pytest.mark.parametrize('name', ['pandaCanFault', 'stockSccFault', 'stockSccLeadFrozen', 'stockSccLeadUnavailable', 'stockFcaFault'])
def test_confirmed_fault_disables_state_machine_and_always_lateral(name):
  event = getattr(log.OnroadEvent.EventName, name)
  events = Events([event])
  machine = state_machine()
  machine.state = log.SelfdriveState.OpenpilotState.enabled
  assert machine.update(events) == (False, False)
  assert events.contains('NO_ENTRY')
  # Exercise the actual controlsd admission helper on serialized event values.
  control = car.CarControl.new_message(enabled=True, latActive=True, longActive=True)
  message = log.Event.new_message()
  message.init('onroadEvents', 1)
  message.onroadEvents[0].name = event
  inhibit_faulted_controls(control, message.onroadEvents)
  assert not (control.enabled or control.latActive or control.longActive)
  events.add(log.OnroadEvent.EventName.buttonEnable)
  assert machine.update(events) == (False, False)


def test_unrelated_events_keep_existing_actuator_admission():
  control = NS(enabled=True, latActive=True, longActive=True)
  inhibit_faulted_controls(control, [NS(name='gasPressedOverride')])
  assert control.enabled and control.latActive and control.longActive
