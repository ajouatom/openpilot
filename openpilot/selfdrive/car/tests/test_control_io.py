"""Exercise the production worker handoff without requiring a vehicle."""
from threading import Event, get_ident
from types import SimpleNamespace as NS

import pytest

from openpilot.common.control_io import ControlIO, Tuning
from openpilot.selfdrive.car import hyundai_kick as kick
from openpilot.selfdrive.car.tests.control_transport import connect_button, connect_lane, SpeedHarness
from openpilot.selfdrive.car.tests.test_hyundai_kick import output, submitted  # noqa: F401
from openpilot.selfdrive.carrot.bluetooth.model import CommandReader, atomic_json, read_json
from openpilot.selfdrive.controls.lib.desire_lib.assistant_lane import AssistantLane

# joongyu01/carrot-wip-dev: carrot-wip's KickOutput lease is inert here (HyundaiSafetyFlags.CANFD_BLINKER_KICK = 0,
# see values.py), so a configured one is not tested; same skip as test_hyundai_kick.py.
kick_inert = pytest.mark.skip(reason='KickOutput is inert on joongyu01/carrot-wip-dev (CANFD_BLINKER_KICK = 0)')


def test_worker_isolation_and_frame_snapshot():
  now = [10.]
  io = ControlIO(lambda: now[0])
  source = {'offset': 1, 'override': 0}
  tuning = Tuning(io, NS(get_int=source.__getitem__), ints=('offset',))
  source.update(offset=2, override=1)
  stale = io.watch(lambda: 3)
  def fail():
    raise OSError
  io.every(fail)
  written = []
  publish = io.writer(written.append)
  publish(1)
  publish(2)
  io.service()
  assert io.errors == 1 and written == [2]
  assert tuning.get_int('offset') == 1 and tuning.get_int('override') == 1
  tuning.begin_frame()
  assert tuning.get_int('offset') == 2
  assert stale.get(.1) == 3
  now[0] += .11
  assert stale.get(.1) is None


def test_disable_during_blocked_owner_acquisition():
  entered, release, done = Event(), Event(), Event()
  main = get_ident()
  io = ControlIO()
  def acquire(enabled):
    assert get_ident() != main
    if enabled:
      entered.set()
      assert release.wait(3.)
      owner.renewed = io.clock()
    owner.held = enabled
  owner = NS(held=False, acquire=acquire)
  lease = kick.KickLease(io, owner)
  io.every(done.set)
  lease.acquire(True)
  io.start()
  try:
    assert entered.wait(2.)
    lease.acquire(False)
    assert not lease.held
    release.set()
    assert done.wait(2.)
    assert not lease.held and not owner.held and not io.errors
  finally:
    release.set()
    io.close()


@kick_inert
@pytest.mark.parametrize('mask', [0, 1, 2, 3])
def test_kick_requires_current_lease_disk_and_model_ack(output, monkeypatch, tmp_path, mask):  # noqa: F811
  gate, _ = output
  now = [10.]
  io = ControlIO(lambda: now[0])
  monkeypatch.setattr(kick, 'RUNTIME', tmp_path)
  model = NS(meta=NS(indicatorIsolationMask=mask))
  gate.bind_io(io)
  gate.update(True, now[0])
  frames = submitted(3)
  assert not gate.isolate(frames, model, now[0])
  io.service()
  assert gate.owner.held and not gate.isolate(frames, model, now[0])
  io.service()
  assert read_json(tmp_path / 'boundary-indicator.json')['mask'] == 1
  assert gate.isolate(frames, model, now[0]) == (frames if mask & 1 else [])
  assert not gate.isolate(submitted(4), model, now[0])
  gate.update(False, now[0])
  assert not gate.owner.held
  io.service()
  assert read_json(tmp_path / 'boundary-indicator.json')['mask'] == 1
  assert not io.errors


@pytest.mark.parametrize('fault', ['cancel', 'delay', 'write'])
def test_journal_does_not_grant_on_io_failure_or_revoke(tmp_path, monkeypatch, fault):
  now = [10.]
  io = ControlIO(lambda: now[0])
  lease = NS(session=object(), held=True, clock=io.clock)
  journal = kick.KickJournal(io, lease)
  monkeypatch.setattr(kick, 'RUNTIME', tmp_path)
  def read(path, default):
    if fault == 'cancel':
      lease.session = None
    if fault == 'delay':
      now[0] += .11
    return {}
  def fail(*args):
    raise OSError
  monkeypatch.setattr(kick, 'read_json', read)
  monkeypatch.setattr(kick, 'atomic_json', fail)
  journal.submit((now[0], 1))
  io.service()
  assert io.errors == int(fault == 'write')
  assert not journal.ready(1, now[0])


@kick_inert
def test_lease_stall_does_not_reuse_previous_mask(output, tmp_path, monkeypatch):  # noqa: F811
  gate, _ = output
  now = [10.]
  io = ControlIO(lambda: now[0])
  monkeypatch.setattr(kick, 'RUNTIME', tmp_path)
  owner = gate.owner
  gate.bind_io(io)
  gate.update(True, now[0])
  io.service()
  gate.journal.submit((10., 1))
  io.service()
  assert gate.journal.ready(1, now[0])
  previous = gate.owner.session
  for t in (10.06, 10.12, 10.18, 10.24):
    now[0] = t
    gate.update(True, t)
  assert not gate.owner.held and gate.owner.session is not previous
  owner.renewed = now[0]
  io.service()
  assert gate.owner.held and not gate.journal.ready(1, now[0])


@pytest.mark.parametrize('channel', ['cruise', 'lane', 'attention'])
def test_button_edges_and_cancellation(tmp_path, channel):
  now = [10.]
  io = ControlIO(lambda: now[0])
  button = CommandReader(channel, tmp_path)
  button.started = 9.
  connect_button(button, io)
  def press(index):
    return dict(id=str(index), address='remote', time=now[0], action='blinkerLeft')
  atomic_json(button.path, dict(events=[press(1), press(2)]))
  io.service()
  assert button.read(now=10.) == 'blinkerLeft'
  now[0] += .03
  assert button.read(now=now[0]) == 'blinkerLeft'
  atomic_json(button.path, dict(events=[press(3)]))
  atomic_json(button.cancelled_path, {'remote': now[0]})
  io.service()
  now[0] += .03
  assert button.read(now=now[0]) is None
  atomic_json(button.path, dict(events=[press(4)]))
  now[0] += .09
  assert button.read(now=now[0]) is None
  io.service()
  now[0] += .03
  assert button.read(now=now[0]) is None and not io.errors


@pytest.mark.parametrize('delay', [.079, .15])
def test_late_lane_command_never_reappears(tmp_path, delay):
  now = [90.]
  io = ControlIO(lambda: now[0])
  lane = AssistantLane(tmp_path, io.clock, native_signal=True)
  connect_lane(lane, io)
  now[0] = 100.
  atomic_json(tmp_path / 'request.json', dict(time=99.05 if delay < .1 else 99.99, id='a' * 43, direction='left'))
  io.service()
  now[0] += delay
  for _ in range(3):
    assert lane.before({'phase': 'off'}) == (None, False)
    io.service()
  assert not io.errors
  assert read_json(tmp_path / 'result.json')['status'] == 'expired'


@kick_inert
@pytest.mark.parametrize('side', [1, 2])
def test_unmasked_request_can_send_on_first_model_confirmation(output, side, monkeypatch, tmp_path):  # noqa: F811
  gate, _ = output
  now = [10.]
  io = ControlIO(lambda: now[0])
  monkeypatch.setattr(kick, 'RUNTIME', tmp_path)
  model = NS(meta=NS(indicatorIsolationMask=0))
  gate.bind_io(io)
  gate.update(True, now[0])
  io.service()
  frames = submitted(side + 2)
  assert not gate.isolate(frames, model, now[0])
  now[0] += .01
  io.service()
  assert not gate.isolate(frames, model, now[0])
  now[0] += .04
  model.meta.indicatorIsolationMask = side
  assert gate.isolate(frames, model, now[0]) == frames
  assert not io.errors


@pytest.mark.parametrize('age', [.30, .379])
def test_signal_age_includes_handoff_delay(tmp_path, age):
  now = [100.]
  io = ControlIO(lambda: now[0])
  lane = AssistantLane(tmp_path, io.clock, native_signal=True)
  connect_lane(lane, io)
  identity = 'a' * 43
  lane.active = dict(direction='left', signal_route='native', id=identity, signal_since=99.5)
  atomic_json(tmp_path / 'request.json', {'time': 99.5, 'id': identity, 'direction': 'left'})
  atomic_json(tmp_path / 'signal.json', dict(time=99.7, id=identity, direction='left', route='native', confirmed=True))
  io.service()
  now[0] = 99.7 + age
  assert lane.request_signal('left', NS(rightBlinker=False)) == (age < .35)
  atomic_json(tmp_path / 'cancel.json', dict(id=identity))
  io.service()
  assert not lane.request_signal('left', NS(rightBlinker=False))


def test_signal_stall_is_missing_evidence_not_a_disable(tmp_path):
  from openpilot.selfdrive.carrot.signal_assist_runtime import SignalAssistRuntime, publish_observation
  from openpilot.selfdrive.carrot.tests.test_signal_assist_runtime import SM
  flag, path = tmp_path / 'enable', tmp_path / 'obs'
  flag.write_text('1')
  now = [10.]
  io = ControlIO(lambda: now[0])
  runtime = SignalAssistRuntime(flag, path)
  runtime.bind_io(io)
  publish_observation({'tracks': []}, 1, 10., 'worker', path)
  io.service()
  assert runtime.read(SM(), now[0])[0]['timestamp'] == 10.
  now[0] += .15
  observation, context = runtime.read(SM(), now[0])
  assert observation is None and context['enabled'] and not io.errors


def test_dash_snapshot_does_not_change_while_queued(tmp_path):
  from opendbc.car.tesla.dash_speed import DashSpeed, SAVE_INTERVAL_S
  io = ControlIO()
  dash = DashSpeed('car', tmp_path / 'dash.json')
  dash.defer_save = io.writer(dash.write_snapshot)
  dash.counts[0] = 5
  dash._dirty = True
  assert dash.maybe_save(SAVE_INTERVAL_S + 1.)
  dash.counts[0] += 1
  assert not dash.path.exists()
  io.service()
  assert read_json(dash.path)['counts'][0] == 5
  assert dash.maybe_save(2 * SAVE_INTERVAL_S + 2.)
  io.service()
  assert read_json(dash.path)['counts'][0] == 6 and not io.errors


def test_slow_settings_do_not_starve_lease(output):  # noqa: F811
  io = ControlIO(split=True)
  entered, release, renewed = Event(), Event(), Event()
  owner = output[0].owner
  main = get_ident()

  def read(key):
    if get_ident() != main:
      entered.set()
      assert release.wait(4.)
    return 1

  def acquire(enabled):
    owner.held = enabled
    owner.renewed = io.clock()
    if enabled:
      renewed.set()

  owner.acquire = acquire
  lease = kick.KickLease(io, owner)
  Tuning(io, NS(get_int=read), ints=('offset',))
  io.start()
  try:
    assert entered.wait(2.)
    lease.acquire(True)
    assert renewed.wait(1.)
    # Remain in the slow read for longer than the lease, renewing from card.
    end = io.clock() + .27
    while io.clock() < end:
      lease.acquire(True)
      assert not release.wait(.02)
    assert lease.held and not io.errors
  finally:
    release.set()
    io.close()
  assert not io.background.errors


@pytest.mark.parametrize('native', [False, True])
@pytest.mark.parametrize('delay', [.05, .08, .11, .21])
def test_cancel_while_lane_reader_stalled(tmp_path, native, delay):
  from openpilot.cereal import car, log
  from openpilot.selfdrive.controls.tests.test_desire_helper_stalk import TestDesireHelperStalkRequest
  fixture = TestDesireHelperStalkRequest()
  fixture.setup_method()
  helper = fixture.helper
  now = [100.]
  io = ControlIO(lambda: now[0])
  lane = helper.assistant_lane = AssistantLane(tmp_path, io.clock, native_signal=native)
  connect_lane(lane, io)
  cs = car.CarState(canValid=True, gearShifter='drive', vEgo=25.)
  state = log.LaneChangeState

  def step():
    helper.update(cs, NS(), True, .5, fixture.carrot_man, NS(), assistant_valid=True)
    return helper.lane_change_state

  io.service()
  assert step() == state.off
  command = {'id': 'b' * 43, 'direction': 'left', 'time': 100.01}
  atomic_json(tmp_path / 'request.json', command)
  now[0] += .05
  io.service()
  assert step() == state.preLaneChange
  if native:
    now[0] += .05
    io.service()
    assert step() == state.preLaneChange and lane.signal_id
    atomic_json(tmp_path / 'signal.json', dict(command, time=io.clock(), route='native', confirmed=True))
  io.service()
  if not native:
    assert not lane.start_allowed()  # Repeated packet from the PRE observation.
  now[0] += .01
  io.service()
  assert lane.start_allowed()
  atomic_json(tmp_path / 'cancel.json', {'id': command['id']})
  # Neither the worker nor a new sample is available to reveal the cancel.
  assert not lane.start_allowed()
  now[0] += delay
  assert step() == state.off
  io.service()
  assert step() == state.off and lane.active is None and not io.errors


@pytest.mark.parametrize('change', ['prune', 'cancel', 'learn'])
def test_button_invalidation_before_next_poll(tmp_path, change):
  now = [10.]
  io = ControlIO(lambda: now[0])
  button = CommandReader('lane', tmp_path)
  button.started = 9.
  connect_button(button, io)
  event = {'id': 'first', 'time': 10., 'action': 'laneLeft', 'address': 'remote'}
  atomic_json(button.path, event)
  io.service()
  if change == 'prune':
    atomic_json(button.path, {'events': []})
    io.service()  # The authoritative daemon publishes a pruned batch directly.
  elif change == 'cancel':
    atomic_json(button.cancelled_path, {'remote': 10.01})
  else:
    atomic_json(button.learning_path, {'address': 'remote', 'until': 12.})
  now[0] += .03
  assert button.read(now=io.clock()) is None
  io.service()
  now[0] += .03
  assert button.read(now=io.clock()) is None
  atomic_json(button.path, dict(event, id='second', time=io.clock(), address='other'))
  io.service()
  now[0] += .03
  assert button.read(now=io.clock()) == 'laneLeft' and not io.errors


@pytest.mark.parametrize('action', ['speed_set', 'gap_set'])
@pytest.mark.parametrize('fault', ['cancel', 'missed_poll', 'late_delivery'])
def test_speed_command_cannot_outlive_cancel_or_stall(tmp_path, action, fault):
  now = [10.]
  params = NS(get_int=lambda key: 1 if key == 'LongitudinalPersonality' else 3)
  speed = SpeedHarness(tmp_path / 'speed', lambda: now[0])
  speed.service(params)
  command = {'id': 'c' * 43, 'time': 10., 'action': action, 'value': 100 if action == 'speed_set' else 3}
  atomic_json(speed.request_path, command)
  now[0] += .08 if fault == 'missed_poll' else .01
  speed.service(params)
  assert speed.pending
  if fault == 'cancel':
    atomic_json(speed.root / 'cancel.json', {'id': command['id']})
  now[0] += .08 if fault == 'late_delivery' else .01
  assert speed.read(allowed=True, current=80., minimum=30., maximum=160.) is None
  speed.service(params)
  assert read_json(speed.root / 'result.json')['status'] == ('cancelled' if fault == 'cancel' else 'expired')
  assert not speed.pending and not speed.io.errors


def test_invalidation_across_processes_and_lost_directory(tmp_path):
  import subprocess
  import sys
  if sys.platform != 'linux':
    pytest.skip('Device inotify')
  io = ControlIO()
  root = tmp_path / 'inputs'
  path = root / 'cancel.json'
  sample = io.watch(lambda: 1, changes=(path,))
  io.service()
  atomic_json(root / 'result.json', {})
  assert sample.get(5.) == 1
  # A different process (e.g. the native Web service) replaces the journal.
  subprocess.run([sys.executable, '-c', 'import os; os.replace("result.json", "cancel.json")'], cwd=root, check=True)
  assert sample.get(5.) is None
  io.service()
  assert sample.get(5.) == 1
  root.rename(tmp_path / 'old')
  root.mkdir()
  assert sample.get(5.) is None
  io.service()
  assert sample.get(5.) is None


@kick_inert
def test_slow_kick_start_does_not_block_lease_or_revive_a_disabled_session(output, monkeypatch):  # noqa: F811
  from threading import Thread
  gate, settings = output
  now = [10.]
  io = ControlIO(lambda: now[0], split=True)
  gate.bind_io(io)
  entered, release, closed = Event(), Event(), Event()
  cs = NS(canValid=True, gearShifter='drive', blinkerLever=False, leftBlinker=False, rightBlinker=False)

  def spawn(*args):
    entered.set()
    assert release.wait(5.)
    return NS(close=closed.set, latest=lambda: pytest.fail('revoked session'))

  monkeypatch.setattr(kick, 'Process', spawn)
  assert gate.request(cs, now[0], True, True) == 0
  task = Thread(target=io.background.service)
  task.start()
  try:
    assert entered.wait(2.)
    for i in range(60):
      now[0] += .01
      settings['CanfdBlinkerKick'] = i != 15
      gate.owner.owner.renewed = now[0]
      gate.owner.acquire(True)
      io.service()
      assert gate.owner.held
      assert gate.request(cs, now[0], True, True) == 0
    assert task.is_alive()
  finally:
    release.set()
    task.join(2.)
  assert closed.is_set() and gate.worker is None
  assert not io.errors and not io.background.errors


def test_indicator_and_buttons_keep_up_while_assistant_stalls(tmp_path):
  from openpilot.selfdrive.car.tests.control_transport import Socket
  from openpilot.selfdrive.carrot import assistant_publisher
  from openpilot.selfdrive.carrot.bluetooth.model import CommandWriter
  from openpilot.selfdrive.carrot.control_messages import Latest
  from openpilot.selfdrive.carrot.indicator_messages import indicator_message, indicator_state

  now = [20.]
  def clock():
    return now[0]

  web, buttons, lamps = Socket(), Socket(), Socket()
  writer = CommandWriter(tmp_path, pm=buttons)
  reader = CommandReader('lane', tmp_path)
  reader.started = clock()
  reader.bind_cereal(sock=buttons, clock=clock)
  indicator = Latest('carrotIndicator', indicator_state, clock, sock=lamps)
  speed = SpeedHarness(tmp_path / 'speed', clock)
  speed.bind_cereal(ControlIO(clock), NS(), sock=web)
  atomic_json(speed.request_path, dict(time=clock(), id='d' * 43, action='speed_set', value=100))
  old = assistant_publisher.build(tmp_path, clock())
  seen = []
  for i in range(60):
    now[0] += .01
    lamps.send('carrotIndicator', indicator_message(False, clock(), dict(mask=1, time=clock()), None))
    if i in (10, 40):
      writer.send('remote', 'laneLeft', clock())
    writer.broadcast(clock())
    action = reader.read(now=clock())
    if action:
      seen.append(action)
    assert indicator.get(.1)['time'] == clock()
    speed.poll()
    assert not speed.pending
  assert seen == ['laneLeft', 'laneLeft']
  web.send('carrotAssistant', old)
  speed.poll()
  assert not speed.pending
  web.send('carrotAssistant', assistant_publisher.build(tmp_path, clock()))
  speed.poll()
  assert speed.pending and speed.read(allowed=True, current=80, minimum=30, maximum=160) is None
  assert speed.outbox[-1]['status'] == 'expired'


def test_live_params_store_read_only_on_invalidation(tmp_path):
  import sys
  if sys.platform != 'linux':
    pytest.skip('Device inotify')
  reads = []

  def read(key):
    reads.append(key)
    return int((tmp_path / key).read_text())

  for key in ('enabled', 'mode'):
    (tmp_path / key).write_text('1')
  params = NS(get_int=read, get_bool=lambda k: bool(read(k)), get_param_path=lambda k: str(tmp_path / k))
  io = ControlIO(lambda: 100.)
  settings = Tuning(io, params, live=('enabled',), live_ints=('mode',))
  reads.clear()
  assert settings.get_bool('enabled') and settings.get_int('mode') == 1 and not reads
  (tmp_path / 'enabled').write_text('0')
  assert not settings.get_bool('enabled') and reads == ['enabled']
  io.service()
  reads.clear()
  assert not settings.get_bool('enabled') and not reads
  (tmp_path / 'mode').write_text('3')
  assert settings.get_int('mode') == 3 and reads == ['mode']


def test_bad_cancel_and_later_cereal_revocation(tmp_path):
  from openpilot.selfdrive.carrot import assistant_publisher
  params = NS(get_int=lambda _: 2)
  speed = SpeedHarness(tmp_path / 'speed', lambda: 20.)
  for name in ('a', 'b'):
    identity = name * 43
    atomic_json(speed.request_path, dict(id=identity, time=20., action='speed_set', value=95))
    if name == 'a':
      (speed.root / 'cancel.json').write_bytes(b'{')
    if name == 'b':
      (speed.root / 'cancel.json').unlink()
      speed = SpeedHarness(tmp_path / 'speed', lambda: 20.)
    speed.service(params)
    if name == 'b':
      revoked = assistant_publisher.build(tmp_path, 20.)
      revoked.carrotAssistant.speed.cancelled = identity
      speed.sock.send('carrotAssistant', revoked)
      speed.poll()
    assert speed.pending
    assert speed.read(allowed=True, current=80., minimum=30., maximum=160.) is None
    assert speed.outbox[-1]['status'] == 'cancelled'
