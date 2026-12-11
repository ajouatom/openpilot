import math
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.carrot.route_speed import route_turn_speed_preview


@pytest.mark.parametrize('speed_kph', [36., 54., 72., 90.])
@pytest.mark.parametrize('curve_length_m', [20, 100, 300])
def test_five_second_advance_does_not_depend_on_curve_length(speed_kph, curve_length_m):
  # A continuous, already deceleration-limited profile; travel at constant speed
  # for this same-input comparison, not a closed-loop vehicle simulation.
  v = speed_kph / 3.6
  profile = [80. - min(50., max(0., x - 150.) * .5) if x <= 250 + curve_length_m else 80.
             for x in range(601)]
  lead_m = int(v * 5.)
  for position in range(0, 220 - lead_m):
    assert route_turn_speed_preview(profile[position:], 1., v) == profile[position + lead_m]


def test_interpolates_preview_boundary_and_keeps_intervening_minimum():
  assert route_turn_speed_preview([80., 60., 40.], 10., 3.) == 50.
  # Looking only at the endpoint would skip this tight bend and return 80.
  assert route_turn_speed_preview([80., 30., 80., 80.], 10., 6.) == 30.


@pytest.mark.parametrize('v', [1., 10., 30., 100.])
def test_never_releases_current_curve_early(v):
  assert route_turn_speed_preview([25., 25., 40., 60., 80.], 10., v) == 25.
  assert route_turn_speed_preview([80.] * 20, 10., v) == 80.


@pytest.mark.parametrize('v', [0., -1., math.nan, math.inf])
def test_stationary_or_invalid_speed_does_not_add_preview(v):
  assert route_turn_speed_preview([80., 30.], 10., v) == 80.


def test_short_horizon_is_bounded_and_no_route_has_no_turn_limit():
  assert route_turn_speed_preview([], 10., 20.) == 300.
  assert route_turn_speed_preview([70.], 10., 20.) == 70.
  assert route_turn_speed_preview([70., 50.], 10., 100.) == 50.


@pytest.mark.parametrize('curve_length', [30., 180.])
def test_production_route_geometry_keeps_baseline_profile_and_adds_preview(monkeypatch, curve_length):
  pytest.importorskip('shapely')
  from openpilot.selfdrive.carrot import carrot_man as module
  from openpilot.selfdrive.carrot.carrot_man import CarrotMan

  # Metre-coordinate polyline through a 30 m-radius bend, using the production
  # resampling, curvature lookup and complete backward speed-table calculation.
  path = [(0., float(d)) for d in range(0, 161, 5)]
  path += [(30. * (1 - math.cos(d / 30.)), 160. + 30. * math.sin(d / 30.))
           for d in range(5, int(curve_length) + 1, 5)]
  monkeypatch.setattr(module, 'get_path_after_distance', lambda *a: (path, 0, path[0]))
  monkeypatch.setattr(module, 'gps_to_relative_xy', lambda path, *_: path)
  man = CarrotMan.__new__(CarrotMan)
  man.params = NS(get_bool=lambda _: True)
  man.navi_points_active, man.navd_active = True, False
  man.navi_points_start_index, man.navi_points = 0, path
  man.carrot_serv = NS(active_carrot=2, vpPosPointLon=0., vpPosPointLat=0., bearing=0.,
                       nRoadLimitSpeed=0., autoNaviSpeedDecelRate=1.5)
  man.sm = {'carState': NS(vEgo=20.)}
  seen = []

  def capture(profile, step, speed):
    seen.append(list(profile))
    return profile[0]

  monkeypatch.setattr(module, 'route_turn_speed_preview', capture)
  baseline = man.carrot_navi_route()
  monkeypatch.setattr(module, 'route_turn_speed_preview', route_turn_speed_preview)
  result = man.carrot_navi_route()
  assert result[:2] == baseline[:2]  # Route display geometry is unchanged.
  assert result[2] == route_turn_speed_preview(seen[0], 10., 20.)
  assert result[2] < baseline[2]
  man.navi_points_active = False
  assert man.carrot_navi_route() == ([], [], 300)
