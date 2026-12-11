import ast
from pathlib import Path
from types import SimpleNamespace as NS

import pytest
from openpilot.cereal import car
from opendbc.car.hyundai.spas import compatible, kick_compatible, SPAS
from opendbc.car.hyundai.values import HyundaiFlags, HyundaiSafetyFlags


@pytest.mark.parametrize('camera', [False, True])
@pytest.mark.parametrize('contract', [False, True])
@pytest.mark.parametrize('bus', [0, 1, 4])
@pytest.mark.parametrize('kick', [False, True])
@pytest.mark.parametrize('control', [False, True])
def test_blinker_kick_needs_protocol_and_camera_scc(camera, contract, bus, kick, control):
  # Retired selection never starts an output; only explicit compatible Kick clears it.
  source = Path('opendbc_repo/opendbc/car/hyundai/interface.py')
  tree = ast.parse(source.read_text(encoding='utf-8'))
  assign = next(n for n in ast.walk(tree) if isinstance(n, ast.Assign) and ast.unparse(n.targets[0]) == 'kick')
  clear = next(n for n in ast.walk(tree) if isinstance(n, ast.If) and 'CanfdBlinkerControl' in ast.unparse(n.test)
               and 'kick' in {x.id for x in ast.walk(n.test) if isinstance(x, ast.Name)})
  flag = next(n for n in ast.walk(tree) if isinstance(n, ast.If) and ast.unparse(n.test) == 'kick')
  ret = car.CarParams.new_message(brand='hyundai', flags=HyundaiFlags.CANFD.value | (HyundaiFlags.CAMERA_SCC.value if camera else 0))
  ret.init('safetyConfigs', 1)
  ret.safetyConfigs[0].safetyModel = 'hyundaiCanfd'
  store = {'CanfdBlinkerKick': kick, 'CanfdBlinkerControl': control}
  params = NS(get_bool=store.get, put_bool=store.__setitem__)
  from opendbc.car.hyundai.stalks import stalk_address, ALT_STALK
  from opendbc.car.hyundai.values import HyundaiExtFlags
  scope = {'params': params, 'docs': False, 'candidate': 'ANY_MODEL',
           'stalk_address': stalk_address, 'ALT_STALK': ALT_STALK, 'HyundaiExtFlags': HyundaiExtFlags,
           'fingerprint': {bus: {**SPAS, 0x3C1: 8 if contract else 16}}, 'CAN': NS(ECAN=bus), 'kick_compatible': kick_compatible, 'ret': ret,
           'HyundaiFlags': HyundaiFlags, 'HyundaiSafetyFlags': HyundaiSafetyFlags}
  legacy = [n for n in ast.walk(tree) if isinstance(n, ast.If) and 'CanfdBlinkerControl' in ast.unparse(n.test)
            and 'compatible' in {x.id for x in ast.walk(n.test) if isinstance(x, ast.Name)}]
  scope['compatible'] = compatible
  exec(compile(ast.Module(body=[assign, clear, *legacy, flag], type_ignores=[]), str(source), 'exec'), scope)
  active = kick and contract and camera and bus % 4 == 0
  assert store['CanfdBlinkerControl'] == (control and not active)
  with car.CarParams.from_bytes(ret.to_bytes()) as cp:
    assert bool(cp.safetyConfigs[0].safetyParam & HyundaiSafetyFlags.CANFD_BLINKER_KICK) == active
    assert not cp.flags & HyundaiFlags.CANFD_SPAS_BLINKERS
    assert not cp.safetyConfigs[0].safetyParam & HyundaiSafetyFlags.CANFD_SPAS_BLINKERS


@pytest.mark.parametrize('missing', [0x165, 0x16A, 0x3C1])
@pytest.mark.parametrize('wrong_length', [None, 8, 16, 24, 32])
def test_kick_rejects_missing_or_wrong_contract(missing, wrong_length):
  contract = {**SPAS, 0x3C1: 8}
  expected = contract[missing]
  if wrong_length is None:
    del contract[missing]
  else:
    contract[missing] = wrong_length
  assert kick_compatible({0: contract}, 0, True) == (wrong_length == expected)


@pytest.mark.parametrize('fingerprint', ['HYUNDAI_IONIQ_5_PE', 'KIA_EV4', 'OTHER_MODEL'])
@pytest.mark.parametrize('passive', [False, True])
def test_model_observers_and_kick_do_not_gate_on_model_name(fingerprint, passive):
  source = Path('openpilot/selfdrive/modeld/modeld.py')
  tree = ast.parse(source.read_text(encoding='utf-8'))
  call = next(n for n in ast.walk(tree) if isinstance(n, ast.Call) and isinstance(n.func, ast.Name) and n.func.id == 'DesireHelper')
  cp = NS(brand='hyundai', passive=passive, carFingerprint=fingerprint,
          safetyConfigs=[NS(safetyParam=HyundaiSafetyFlags.CANFD_BLINKER_KICK)])
  for name in ('boundary_indicator_supported', 'kick_supported'):
    expr = next(k.value for k in call.keywords if k.arg == name)
    assert eval(compile(ast.Expression(expr), str(source), 'eval'), {'CP':cp, 'HyundaiSafetyFlags':HyundaiSafetyFlags}) == (not passive)


@pytest.mark.parametrize('camera', [False, True])
@pytest.mark.parametrize('length', [None, 8, 16, 32])
def test_hold_capability_follows_camera_message(camera, length):
  from opendbc.car.hyundai.values import HyundaiExtFlags
  source = Path('opendbc_repo/opendbc/car/hyundai/interface.py')
  tree = ast.parse(source.read_text(encoding='utf-8'))
  node = next(n for n in ast.walk(tree) if isinstance(n, ast.If) and 'CANFD_INDICATOR_HOLD' in ast.unparse(n) and len(n.body) == 1)
  ret = NS(flags=HyundaiFlags.CAMERA_SCC if camera else 0, extFlags=0)
  exec(compile(ast.Module(body=[node],type_ignores=[]),str(source),'exec'),
       {'ret':ret, 'fingerprint':{2:{0x1EA:length}}, 'CAN':NS(CAM=2), 'HyundaiFlags':HyundaiFlags, 'HyundaiExtFlags':HyundaiExtFlags})
  assert bool(ret.extFlags & HyundaiExtFlags.CANFD_INDICATOR_HOLD) == (camera and length == 32)


def test_retired_settings_cannot_be_selected_and_send_mode_is_an_explicit_choice():
  import json
  catalog = json.loads(Path('openpilot/selfdrive/carrot_settings.json').read_text(encoding='utf8'))
  params = {item['name']: item for item in catalog['params']}
  for name in ('CanfdBlinkerControl', 'CanfdBlinkerTest'):
    assert name not in params
    assert name not in json.dumps(catalog['menu'])
  assert params['CanfdBlinkerKick']['default'] == 0
  mode = params['CanfdBlinkerKickMode']
  assert (mode['control'], mode['min'], mode['max'], mode['default']) == ('select', 0, 1, 1)
  assert mode['options']['ko'] == ['ECU 응답 필수', '피기백 허용']
