import ast
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

from openpilot.cereal import car, log
from openpilot.selfdrive.selfdrived.vehicle_faults import VehicleFaultMonitor, inhibit_faulted_controls
from openpilot.selfdrive.selfdrived.tests.test_model_startup_events import Events, Messages, state_machine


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


def test_casper_recovered_evidence_is_opt_in_and_survives_serialization():
  cs = car.CarState.new_message()
  assert not cs.stockSccNoLeadRecovery
  assert not cs.stockSccNoLeadInterruption
  cs.stockSccNoLeadRecovery = True
  with car.CarState.from_bytes(cs.to_bytes()) as read:
    assert read.stockSccNoLeadRecovery
    assert not read.stockSccFault


def test_casper_diagnostics_do_not_disengage_but_a_panda_fault_still_does():
  # Run the controller fault section of update_events without starting hardware or IPC.
  tree = ast.parse((Path(__file__).parents[1] / 'selfdrived.py').read_text(encoding='utf8'))
  cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'SelfdriveD')
  body = next(n.body for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == 'update_events')
  start = next(i for i, n in enumerate(body) if isinstance(n, ast.If) and 'update_pandas' in ast.unparse(n.test))
  end = next(i for i, n in enumerate(body) if i > start and isinstance(n, ast.For) and 'pandaStates' in ast.unparse(n.iter))
  check = compile(ast.Module(body[start:end], type_ignores=[]), '<vehicle events>', 'exec')
  sm = Messages(valid=True, healthy=True)
  sm.logMonoTime = {}
  state = NS(sm=sm, vehicle_fault_monitor=VehicleFaultMonitor(), events=Events(), CP=NS(carFingerprint='HYUNDAI_CASPER_EV'))
  cs = car.CarState.new_message(canValid=True, stockSccFault=True, stockFcaFaultConfirmed=True,
                                stockSccLeadUnavailable=True, stockSccLeadFrozen=True)
  for i in range(31):
    state.events.clear()
    cs.radarInput.receiveMonoTime = sm.logMonoTime['pandaStates'] = 1_000_000_000 + i * 100_000_000
    sm['pandaStates'] = [panda(max(i - 20, 0) * 100, passive=i > 20, fault=i > 20)]
    exec(check, {'self': state, 'CS': cs, 'EventName': log.OnroadEvent.EventName})
    assert state.events == ({log.OnroadEvent.EventName.pandaCanFault} if i >= 25 else set())


@pytest.mark.parametrize('name', ['pandaCanFault', 'stockSccFault', 'stockSccLeadFrozen', 'stockSccLeadUnavailable', 'stockFcaFault'])
def test_explicit_fault_event_disables_state_machine_and_always_lateral(name):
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
