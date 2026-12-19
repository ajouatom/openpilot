from openpilot.selfdrive.modeld.dm_session_pause import SessionPause


class FakeParams:
  def __init__(self, **values):
    self.values, self.reads = values, 0

  def get_bool(self, key):
    self.reads += 1
    return self.values.get(key, False)


class Clock:
  def __init__(self):
    self.t = 0.

  def __call__(self):
    return self.t


def test_session_marker_pauses_and_clearing_it_resumes_on_next_poll():
  params, clock = FakeParams(DriverMonitoringSessionDisabled=True), Clock()
  pause = SessionPause(params, clock=clock)
  assert pause.update()

  params.values["DriverMonitoringSessionDisabled"] = False
  clock.t = 0.49
  assert pause.update()  # not polled again yet
  clock.t = 0.5
  assert not pause.update()


def test_driver_view_keeps_inference_while_session_disabled():
  pause = SessionPause(FakeParams(DriverMonitoringSessionDisabled=True, IsDriverViewEnabled=True), clock=Clock())
  assert not pause.update()


def test_params_are_polled_at_most_twice_per_second():
  params, clock = FakeParams(), Clock()
  pause = SessionPause(params, clock=clock)
  for i in range(20):  # one second of 20 Hz frames
    clock.t = i * 0.05
    assert not pause.update()
  assert params.reads <= 2 * 2  # two polls, up to two reads each
