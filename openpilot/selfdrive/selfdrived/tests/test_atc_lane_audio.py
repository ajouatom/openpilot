"""Execute the actual event method without starting controls or live IPC."""

import ast
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

from openpilot.cereal import log

LCS, LCD = log.LaneChangeState, log.LaneChangeDirection


@pytest.fixture
def audio():
  source = Path(__file__).parents[1] / 'selfdrived.py'
  cls = next(n for n in ast.parse(source.read_text(encoding='utf8')).body if isinstance(n, ast.ClassDef) and n.name == 'SelfdriveD')
  fn = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == 'update_atc_events')
  scope = {
    'LaneChangeState': LCS,
    'LaneChangeDirection': LCD,
    'EventName': NS(audioLaneChange='lane', audioTurn='turn'),
    'time': NS(monotonic_ns=lambda: 10_000_000_000),
  }
  exec(compile(ast.Module(body=[fn], type_ignores=[]), str(source), 'exec'), scope)

  class SM(dict):
    pass

  # Use real cereal enums: their equality with integer constants does not imply
  # matching dictionary hashes. Integer-only stand-ins missed dropped cues.
  model = log.ModelDataV2.new_message()
  model.meta.laneChangeState = 'off'
  model.meta.laneChangeDirection = 'right'
  model.meta.atcLaneChange = True
  sm = SM(carrotMan=NS(atcType='fork right prepare'), modelV2=model)
  sm.alive, sm.valid, sm.updated = (dict.fromkeys(sm, True) for _ in range(3))
  cues = []
  obj = NS(sm=sm, atc_type_last='', atc_lane_change_state_last=None, atc_turn_start=0, atc_turn_direction=LCD.none, events=NS(add=cues.append))

  def step(state=None, nav=None):
    if state is not None:
      sm['modelV2'].meta.laneChangeState = state
    if nav is not None:
      sm['carrotMan'].atcType = nav
    # Match the SubMaster reader boundary, including serialized enum values.
    with log.ModelDataV2.from_bytes(sm['modelV2'].as_reader().as_builder().to_bytes()) as decoded:
      current = sm['modelV2']
      sm['modelV2'] = decoded
      scope['update_atc_events'](obj)
      sm['modelV2'] = current

  step()
  return NS(sm=sm, obj=obj, cues=cues, step=step)


def test_navigation_phase_alone_no_longer_announces_lane_change(audio):
  audio.step(LCS.preLaneChange, 'fork right')
  audio.step()
  assert audio.cues == []


@pytest.mark.parametrize('nav', ['fork right prepare', 'fork right', 'atc right'])
def test_actual_start_announces_once_and_again_for_each_completed_lane(audio, nav):
  audio.step(LCS.preLaneChange, nav)
  audio.step(LCS.laneChangeStarting)
  for _ in range(20):
    audio.step()
  assert audio.cues == ['lane']
  audio.step(LCS.laneChangeFinishing)
  audio.step(LCS.preLaneChange)
  assert audio.cues == ['lane']
  audio.step(LCS.laneChangeStarting)
  assert audio.cues == ['lane', 'lane']


@pytest.mark.parametrize('block', ['nav_invalid', 'nav_dead', 'model_invalid', 'model_dead', 'opposite', 'no_atc', 'not_updated'])
def test_no_cue_for_invalid_or_unrelated_lane_start(audio, block):
  audio.step(LCS.preLaneChange)
  if block == 'nav_invalid':
    audio.sm.valid['carrotMan'] = False
  elif block == 'nav_dead':
    audio.sm.alive['carrotMan'] = False
  elif block == 'model_invalid':
    audio.sm.valid['modelV2'] = False
  elif block == 'model_dead':
    audio.sm.alive['modelV2'] = False
  elif block == 'opposite':
    audio.sm['modelV2'].meta.laneChangeDirection = LCD.left
  elif block == 'no_atc':
    audio.sm['carrotMan'].atcType = ''
  else:
    audio.sm.updated['modelV2'] = False
  audio.step(LCS.laneChangeStarting)
  assert audio.cues == []


def test_restart_or_recovery_during_active_change_does_not_reannounce(audio):
  audio.obj.atc_lane_change_state_last = None
  audio.step(LCS.laneChangeStarting)
  assert audio.cues == []
  audio.sm.valid['modelV2'] = False
  audio.step()
  audio.sm.valid['modelV2'] = True
  audio.step()
  assert audio.cues == []


def test_left_atc_driver_confirmed_change_also_announces_at_start(audio):
  audio.sm['modelV2'].meta.laneChangeDirection = LCD.left
  audio.step(LCS.preLaneChange, 'fork left')
  audio.step(LCS.laneChangeStarting)
  assert audio.cues == ['lane']


@pytest.mark.parametrize('direction', ['left', 'right'])
@pytest.mark.parametrize('phase', ['fork', 'atc', 'turn', 'fork prepare', 'turn prepare'])
def test_matching_navigation_does_not_announce_manual_change(audio, direction, phase):
  nav = phase.replace(' prepare', '') + ' ' + direction + (' prepare' if 'prepare' in phase else '')
  audio.sm['modelV2'].meta.laneChangeDirection = direction
  audio.sm['modelV2'].meta.atcLaneChange = False
  audio.step(LCS.preLaneChange, nav)
  audio.cues.clear()  # A separate turn-navigation cue is outside this test.
  audio.step(LCS.laneChangeStarting)
  assert audio.cues == []


def test_missing_origin_in_old_message_is_silent(audio):
  audio.sm['modelV2'] = log.ModelDataV2.new_message()
  audio.sm['modelV2'].meta.laneChangeDirection = 'right'
  audio.step(LCS.preLaneChange, 'fork right')
  audio.step(LCS.laneChangeStarting)
  assert audio.cues == []


def test_late_origin_during_existing_change_does_not_announce(audio):
  audio.sm['modelV2'].meta.atcLaneChange = False
  audio.step(LCS.preLaneChange, 'atc right')
  audio.step(LCS.laneChangeStarting)
  audio.sm['modelV2'].meta.atcLaneChange = True
  audio.step()
  assert audio.cues == []
