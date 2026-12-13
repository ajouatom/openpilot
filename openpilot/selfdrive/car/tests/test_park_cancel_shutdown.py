# owner 12-13: in P the cancel (pause) button shuts the device down only after a 1 s hold; a brush used to do it.
from opendbc.car import DT_CTRL, structs
from openpilot.cereal import car
from openpilot.selfdrive.car.car_specific import CarSpecificEvents, PARK_SHUTDOWN_HOLD_FRAMES

ButtonType = structs.CarState.ButtonEvent.Type


class Params:
  def __init__(self):
    self.values = {}

  def put_bool(self, key, value):
    self.values[key] = value

  def get_bool(self, key):
    return self.values.get(key, False)


def make():
  ev = CarSpecificEvents(car.CarParams.new_message(brand='hyundai', pcmCruise=False))
  ev.params = Params()
  return ev


def step(ev, gear='park', press=None):
  cs = car.CarState.new_message(gearShifter=gear, cruiseState={'available': True})
  if press is not None:
    cs.buttonEvents = [{'type': ButtonType.cancel, 'pressed': press}]
  ev.create_common_events(cs, cs)
  return ev.params.values.get("DoShutdown", False)


def test_hold_for_one_second_in_park_shuts_down():
  assert PARK_SHUTDOWN_HOLD_FRAMES == int(1.0 / DT_CTRL)
  ev = make()
  assert not step(ev, press=True)
  for _ in range(PARK_SHUTDOWN_HOLD_FRAMES - 2):
    assert not step(ev)
  assert step(ev)


def test_brush_or_short_press_does_not_shut_down():
  ev = make()
  step(ev, press=True)
  for _ in range(PARK_SHUTDOWN_HOLD_FRAMES // 2):
    step(ev)
  assert not step(ev, press=False)
  for _ in range(PARK_SHUTDOWN_HOLD_FRAMES * 2):
    assert not step(ev)


def test_hold_outside_park_does_not_count():
  ev = make()
  step(ev, gear='drive', press=True)
  for _ in range(PARK_SHUTDOWN_HOLD_FRAMES * 2):
    assert not step(ev, gear='park')
