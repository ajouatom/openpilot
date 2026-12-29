import base64
import json
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
import hud_protocol as p
from hud_camera import preview_nv12, WIDTH, HEIGHT


def test_preview_preserves_full_camera_field_and_uv_order():
  width, height, stride = WIDTH * 2, HEIGHT * 2, WIDTH * 2 + 16
  y = np.arange(height * stride, dtype=np.uint8).reshape(height, stride)
  uv = np.zeros((height // 2, stride), np.uint8)
  uv[:, 0::2] = 71
  uv[:, 1::2] = 183
  frame = SimpleNamespace(width=width, height=height, stride=stride, uv_offset=height * stride,
                          data=y.tobytes() + uv.tobytes() + b'padding beyond NV12 planes')
  out = np.frombuffer(preview_nv12(frame), np.uint8)
  np.testing.assert_array_equal(out[:WIDTH * HEIGHT].reshape(HEIGHT, WIDTH), y[::2, :width:2])
  assert np.all(out[WIDTH * HEIGHT::2] == 71)
  assert np.all(out[WIDTH * HEIGHT + 1::2] == 183)


def test_stale_and_oversized_display_data_are_not_shown(tmp_path, monkeypatch):
  path = tmp_path / 'hud'
  monkeypatch.setattr(p, 'HUD_PACKET', path)
  monkeypatch.setattr(p.time, 'monotonic', lambda: 10.)
  for data in (p.HEADER.pack(9.) + b'{"version":1}', b'x' * (p.MAX_HUD_BYTES + 20), b'bad'):
    path.write_bytes(data)
    monkeypatch.setattr(p, '_next_snapshot_read', 0.)
    assert p.read_snapshot() is None
  path.write_bytes(p.HEADER.pack(9.9) + json.dumps({'version':1, 'params':{}}).encode())
  monkeypatch.setattr(p, '_next_snapshot_read', 0.)
  assert p.read_snapshot()[1]['version'] == 1


def test_publisher_does_not_replay_stale_or_duplicate_snapshots(tmp_path, monkeypatch):
  publisher = object.__new__(p.Publisher)
  publisher.path = tmp_path / 'publisher'
  publisher.last_sent = 0.
  monkeypatch.setattr(p.time, 'monotonic', lambda: 10.)
  assert publisher.packet() is None
  publisher.path.write_bytes(p.HEADER.pack(9.9) + b'latest')
  assert publisher.packet() == b'latest'
  assert publisher.packet() is None
  publisher.path.write_bytes(p.HEADER.pack(8.) + b'stale')
  assert publisher.packet() is None
  publisher.path.write_bytes(p.HEADER.pack(9.99) + b'x' * (96 * 1024 + 1))
  assert publisher.packet() is None


def test_remote_gps_forwards_only_fix_and_clears_on_loss(monkeypatch):
  from openpilot.cereal import log
  import hud
  key = 'gpsLocationExternal'
  event = log.Event.new_message(gpsLocationExternal={'hasFix': True, 'latitude': 37., 'longitude': 127., 'speed': 12.})

  class Source:
    updated = dict.fromkeys(p.SERVICES, False)
    logMonoTime = {key: 123}
    valid = {key: True}

    def __getitem__(self, name):
      return getattr(event, name)

  builder = object.__new__(p.SnapshotBuilder)
  builder.sm, builder.cached = Source(), {}
  builder.sm.updated[key] = True
  builder._update_events(log)
  record = dict(events=builder.cached, sent=10., valid={key: True}, alive={key: True}, mono={key: 123}, received={key: 10.})
  monkeypatch.setattr(hud, 'read_snapshot', lambda: (11., record))
  remote = hud.RemoteSubMaster([key])
  remote.update()
  assert remote.alive[key] and remote.valid[key] and remote[key].hasFix
  assert remote[key].latitude == remote[key].longitude == remote[key].speed == 0
  monkeypatch.setattr(hud, 'read_snapshot', lambda: None)
  remote.update()
  assert not remote.alive[key] and not remote.valid[key]


def test_optional_gps_never_displaces_dm_or_video():
  key = 'gpsLocationExternal'
  data = dict(events={key: 'x' * 250}, received={key: 10.}, mono={key: 123}, alive={key: True}, valid={key: True},
              cameras={'road': 'x' * (96 * 1024 - 230)}, dm_eyes=[.1, 'DM FACE', 0, 0, 1, 1])
  sent = json.loads(p.encode_snapshot(data))
  assert sent['cameras'] == data['cameras'] and sent['dm_eyes'] == data['dm_eyes']
  for field in ('events', 'received', 'mono', 'alive', 'valid'):
    assert key in data[field] and key not in sent[field]


def test_jetson_speed_camera_age_is_relative_to_the_source_clock(monkeypatch):
  from openpilot.cereal import log
  import hud
  key = 'carrotNavi'
  event = log.Event.new_message(carrotNavi=dict(connected=True, speed=dict(
    meta=dict(present=True, receivedMonoTimeNanos=98_000_000_000), sdiPresent=True,
    sdiType=1, sdiSpeedLimitKph=90, sdiDistanceM=350)))
  data = dict(events={key: base64.b64encode(event.to_bytes())}, sent=100., mono={key: 1},
              alive={key: True}, valid={key: True}, received={key: 100.})
  remote = hud.RemoteSubMaster([key])
  for received in (40., 240.):
    monkeypatch.setattr(hud, 'read_snapshot', lambda: (received, data))
    data['mono'][key] += 1
    remote.update()
    speed = remote[key].speed
    assert speed.meta.present and speed.meta.receivedMonoTimeNanos == (received - 2.) * 1e9
    assert speed.sdiSpeedLimitKph == 90 and speed.sdiDistanceM == 350
