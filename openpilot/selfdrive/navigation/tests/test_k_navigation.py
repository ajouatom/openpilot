from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.selfdrive.navigation.map_client import MapInput
from openpilot.selfdrive.navigation.odin import encode_nav_instruction


@pytest.mark.parametrize('distance', [float('nan'), float('inf'), -float('inf')])
def test_invalid_distance_clears_command(distance):
  assert not encode_nav_instruction('turn', 'right', distance, distance_mode='log1p', include_destination=True).any()


@pytest.mark.parametrize('kind,side,code', [('turn', 'right', 10), ('merge', 'left', 38), ('arrive', 'right', 5),
                                            ('off ramp', 'straight', 17), ('invalid', '', None)])
def test_k_navigation_separate_from_jetlink_and_cleared_on_expiry(monkeypatch, kind, side, code):
  from openpilot.selfdrive.navigation import map_client
  monkeypatch.setattr(map_client.time, 'monotonic', lambda: 10.)
  client = MapInput()
  client.client = NS(is_connected=lambda: True, recv=lambda _: None)
  client.image, client.image_time, client.route_time = np.ones((256, 256), np.uint8), 9.8, 123

  class SM(dict):
    pass

  step = NS(type=kind, modifier=side, distance=100)
  sm = SM(navInstructionCarrot=NS(maneuverType=kind, maneuverModifier=side, maneuverDistance=100, allManeuvers=[step]),
          navRoute=NS(carrotRouteId=123))
  sm.valid = {'navInstructionCarrot': True, 'navRoute': True}
  sm.recv_time = {'navInstructionCarrot': 10.}
  local = NS(k_navigation=True, views={'nav_map': None})
  for model in (local, NS(small=local, views={}), NS(small=local, views={'nav_map': None})):
    result = client.update(model, sm, 0.)
    assert 'nav_map' in result
    vector = result['k_navigation']
    assert vector.shape == (1, 47) and vector.dtype == np.float32
    if code is not None:
      assert vector[0, code] == 1 and vector[0, -1] == pytest.approx(np.log1p(1.))
    else:
      assert not vector.any()
    if kind == 'turn':
      assert result['navigation'][10] == 1 and result['navigation'][-1] == 1
    if kind in ('merge', 'arrive'):
      assert not result['navigation'].any()
  assert 'k_navigation' not in client.update(NS(views={'nav_map': None}), sm, 0.)
  sm.recv_time['navInstructionCarrot'] = 8.
  assert client.update(local, sm, 0.) == {}
