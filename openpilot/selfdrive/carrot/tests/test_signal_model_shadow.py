import json
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.carrot import signal_model_shadow as shadow


class Inputs(dict):
  def __init__(self):
    ts = [10*(i/32)**2 for i in range(33)]
    model = NS(velocity=NS(t=ts, x=[20-t for t in ts]), position=NS(y=[0.]*33),
               meta=NS(laneChangeState='off'), frameId=0)
    cs = NS(vEgo=20., canValid=True, brakePressed=False, gasPressed=False, rightBlinker=False, leftBlinker=False, softHoldActive=0)
    super().__init__(carState=cs, carControl=NS(longActive=True), modelV2=model,
                     radarState=NS(leadOne=NS(status=False), leadTwo=NS(status=False)))
    self.valid = dict.fromkeys(self, True)
    self.alive = self.valid.copy()
    self.carrot = NS(_prepare_runtime=NS(mode=2, yaw_deg_s=0.), trafficLightDetectMode=2, signal_detection_suspended=False,
                     myDrivingMode=NS(name='Normal'), xState=NS(name='e2eCruise'), trafficState=NS(name='green'), mode='acc',
                     prepare_control_active=False, prepare_decision=NS(reason='no_red'), signal_observation_color=1)
    self.events = []
    self.grace_events = []
    self.observer = shadow.SignalModelShadow(self.emit)
    self.clock = 100.

  def emit(self, name, **event):
    json.dumps(event, allow_nan=False)
    if name == 'signalModelShadowGrace':
      assert event['rule'] == 'bend_grace'
      self.grace_events.append(event)
      return
    assert name == 'signalModelShadow'
    self.events.append(event)

  def run(self, n=1, target=0., step=.05):
    for _ in range(n):
      self.clock += step
      self.recv_time = dict.fromkeys(self, self.clock)
      self.logMonoTime = {'modelV2': round(self.clock*1e9)}
      self['modelV2'].frameId += 1
      self.observer.record(self, self.carrot, target, False)


@pytest.fixture
def sm(monkeypatch):
  inputs = Inputs()
  monkeypatch.setattr(shadow, 'time', NS(monotonic=lambda: inputs.clock + .01))
  inputs.run()  # establish the previous plan
  return inputs


def test_red_then_green_independent_trials_and_no_control_writes(sm):
  sm.run(11)
  assert [(e['phase'], e['rule']) for e in sm.events] == [('start', 'all_red')]
  first = sm.events[0]
  assert first['v3_kph'] == pytest.approx(61.2)
  assert first['v5_kph'] == pytest.approx(54.)
  sm['modelV2'].position.y[-1] = -8.
  sm.run(11)
  assert [e['rule'] for e in sm.events if e['phase'] == 'start'] == ['all_red', 'bend']
  sm.run(45)
  assert sm.events[-1]['shadow_a'] == pytest.approx(-.5)
  sm.carrot.signal_observation_color = 2
  sm.run(40)
  ends = [e for e in sm.events if e['phase'] == 'end']
  assert len(ends) == 2 and all(e['reason'] == 'green' and e['shadow_a'] == 0. for e in ends)
  assert ends[0]['target_delta_kph'] > ends[1]['target_delta_kph'] > 0
  assert len(sm.events) < 18
  assert not sm.carrot.prepare_control_active and sm.carrot.xState.name == 'e2eCruise'
  assert sm['carControl'].longActive


def test_yaw_entry_stronger_braking_and_recovery(sm):
  sm.carrot._prepare_runtime.yaw_deg_s = -1.6
  sm.run(12, target=-1.)
  assert len(sm.events) == 2 and all(e['shadow_a'] == -1. for e in sm.events)
  sm.carrot._prepare_runtime.yaw_deg_s = None
  sm['modelV2'].velocity.x = [20-.25*t for t in sm['modelV2'].velocity.t]
  sm.carrot.xState.name = 'e2eStopPrepare'
  sm.run(10, target=-1.)
  sm['modelV2'].velocity.x = [20.]*33
  sm.run()
  assert all(e['phase'] == 'end' and e['reason'] == 'model_recovered' and e['target_delta_kph'] == 0 for e in sm.events[-2:])


def test_curve_needs_both_red_and_a_sustained_model_drop(sm):
  model = sm['modelV2']
  model.position.y[-1] = 10.
  sm.carrot.signal_observation_color = 0
  sm.run(25)
  sm.carrot.signal_observation_color = 1
  model.velocity.x = [20.]*33
  sm.run(25)
  model.velocity.x = [20-t for t in model.velocity.t]
  model.meta.laneChangeState = 'laneChangeStarting'
  sm.run(25)
  model.meta.laneChangeState = 'off'
  sm.run(9)
  assert not sm.events


def test_target_difference_integrates_only_completed_intervals(sm):
  sm.run(11)
  sm.run(1)
  sm.carrot.signal_observation_color = 2
  sm.run()
  assert sm.events[-1]['target_delta_kph'] == pytest.approx(3.6 * .05 * (.0125 + .025), abs=.00005)
  assert sm.events[-1]['elapsed_s'] == pytest.approx(.1)


@pytest.mark.parametrize('reason', ['brake', 'gas', 'lane_change', 'lead', 'lost_red', 'mixed', 'disabled', 'invalid_input',
                                    'invalid_trajectory', 'model_gap', 'planner_handover', 'control_inactive'])
def test_cancel_and_clear_history(sm, reason):
  sm.run(14)
  if reason == 'brake':
    sm['carState'].brakePressed = True
  elif reason == 'gas':
    sm['carState'].gasPressed = True
  elif reason == 'lane_change':
    sm['carState'].rightBlinker = True
  elif reason == 'lead':
    sm['radarState'].leadTwo = NS(status=True, dRel=50.)
  elif reason in ('lost_red', 'mixed'):
    sm.carrot.signal_observation_color = 0 if reason == 'lost_red' else 3
  elif reason == 'disabled':
    sm.carrot._prepare_runtime.mode = 0
  elif reason == 'invalid_input':
    sm.valid['radarState'] = False
  elif reason == 'invalid_trajectory':
    sm['modelV2'].velocity.x[-1] = float('nan')
  elif reason == 'planner_handover':
    sm.carrot.xState.name = 'e2eStop'
  elif reason == 'control_inactive':
    sm['carControl'].longActive = False
  sm.run(step=.25 if reason == 'model_gap' else .05)
  assert sm.events[-1]['phase'] == 'end' and sm.events[-1]['reason'] == reason
  assert all(trial.since is None for trial in sm.observer.trials)


def test_no_confirmation_across_gap_or_repeated_radar_trigger(sm):
  sm.run(9)
  for _ in range(20):
    sm.observer.record(sm, sm.carrot, -1., False)
  sm.run(step=.3)
  sm.run(10)
  assert not sm.events
  sm.run()
  assert sm.events[0]['phase'] == 'start'
  assert sm.events[0]['shadow_a'] == pytest.approx(-.0125)


def test_diagnostic_failure_cannot_escape(sm):
  def unavailable(*args, **kwargs):
    raise RuntimeError('log sink unavailable')

  sm.observer.emit = unavailable
  sm.run(15)
  assert sm.observer.failed
  assert not sm.carrot.prepare_control_active


def mismatch(sm, offset=6., slope=1.5):
  model = sm['modelV2']
  model.velocity.x = [20 + offset/3.6 - slope*t for t in model.velocity.t]


def test_comparison_never_arms_during_mismatch(sm):
  sm['modelV2'].position.y[-1] = -12.
  sm.run(9)
  mismatch(sm)
  sm.run(30)
  mismatch(sm, 0.)
  sm.run(10)
  assert not sm.grace_events and not sm.events
  sm.run()
  assert sm.grace_events[0]['frame_id'] == sm.events[-1]['frame_id']


def test_short_offset_only_extends_the_active_bend_comparison(sm):
  sm.carrot._prepare_runtime.yaw_deg_s = 2.
  sm.run(15)
  mismatch(sm)
  sm.run(5)
  assert [e['reason'] for e in sm.events[-2:]] == ['speed_mismatch']*2
  assert len(sm.grace_events) == 1
  mismatch(sm, 0.)
  sm.run(3)
  sm.carrot.signal_observation_color = 2
  sm.run()
  end = sm.grace_events[-1]
  assert (end['phase'], end['reason'], end['mismatch_frames']) == ('end', 'green', 5)
  assert end['target_delta_kph'] > sm.events[-1]['target_delta_kph']
  sm.carrot.signal_observation_color = 1
  sm.run(11)
  assert sm.grace_events[-1]['mismatch_frames'] == 0


@pytest.mark.parametrize('offset,slope,frames', [(6., 1.5, 6), (-6., 1.5, 6), (8.1, 1.5, 1), (6., .5, 1), (-6., .1, 1)])
def test_comparison_rejects_prolonged_large_or_recovered_offsets(sm, offset, slope, frames):
  sm['modelV2'].position.y[-1] = 8.
  sm.run(11)
  mismatch(sm, offset, slope)
  sm.run(frames)
  assert sm.grace_events[-1]['reason'] == 'speed_mismatch'
  assert sm.grace_events[-1]['mismatch_frames'] == frames - 1


@pytest.mark.parametrize('reason', ['lost_red', 'brake', 'lead', 'model_gap', 'planner_handover', 'lane_change', 'invalid_input'])
def test_mismatch_never_delays_other_exits(sm, reason):
  sm['modelV2'].position.y[-1] = 8.
  sm.run(11)
  mismatch(sm)
  sm.run()
  if reason == 'lost_red':
    sm.carrot.signal_observation_color = 0
  elif reason == 'brake':
    sm['carState'].brakePressed = True
  elif reason == 'lead':
    sm['radarState'].leadOne = NS(status=True, dRel=20.)
  elif reason == 'planner_handover':
    sm.carrot.xState.name = 'e2eStop'
  elif reason == 'lane_change':
    sm['carState'].rightBlinker = True
  elif reason == 'invalid_input':
    sm.valid['modelV2'] = False
  sm.run(step=.2 if reason == 'model_gap' else .05)
  assert sm.grace_events[-1]['reason'] == reason
  assert sm.observer.grace.since is None
