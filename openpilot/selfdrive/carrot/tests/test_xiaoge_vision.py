import json
import sys
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from dataclasses import replace
from io import BytesIO
from types import ModuleType, SimpleNamespace

import numpy as np
import pytest
from PIL import Image

import openpilot.cereal.messaging as messaging
from openpilot.selfdrive.carrot.xiaoge import v_asm_server
from openpilot.selfdrive.carrot.xiaoge.v_asm_server import VASMService
from openpilot.selfdrive.carrot.xiaoge.xiaoge_vision import (
  XIAOGE_BLINDSPOT_TIMEOUT_NS,
  XIAOGE_LANE_TIMEOUT_NS,
  XiaogeVisionResult,
  apply_xiaoge_vision_result,
  merge_xiaoge_lane_type,
  parse_xiaoge_vision_payload,
  xiaoge_blindspot_vision,
)


@pytest.fixture
def message_transport(monkeypatch):
  """Replace native sockets while retaining SubMaster, PubMaster and cereal."""
  sockets = {}
  sent = []

  class Socket:
    data = None

    def receive(self, non_blocking=False):
      data, self.data = self.data, None
      return data

  class Poller:
    def poll(self, _timeout):
      return [sock for sock in sockets.values() if sock.data is not None]

  def sub_sock(service, **_kwargs):
    sockets[service] = Socket()
    return sockets[service]

  def publish(service, valid=True, **data):
    message = messaging.new_message(service, valid=valid)
    setattr(message, service, data)
    sockets[service].data = message.to_bytes()

  monkeypatch.setattr(messaging, "Poller", Poller)
  monkeypatch.setattr(messaging, "sub_sock", sub_sock)
  monkeypatch.setattr(messaging, "pub_sock", lambda service: SimpleNamespace(send=lambda data: sent.append((service, data))))
  return SimpleNamespace(publish=publish, sent=sent)


@pytest.fixture
def gate_service(message_transport):
  service = VASMService.__new__(VASMService)
  service.lock = threading.Lock()
  service.vasm_gate = {}
  service.next_side = "left"
  service.inference = SimpleNamespace(configured_sides=("left", "right"))
  service.sm = messaging.SubMaster(["carState", "modelV2"])
  return service


def vision_payload(**overrides) -> bytes:
  data = {
    "type": "xiaogeVision",
    "version": 1,
    "lane": {"leftLine": 0, "rightLine": 1, "valid": True, "receivedMonoTimeNanos": 1_000_000_000},
    "blindspot": {"left": True, "right": False, "valid": True, "receivedMonoTimeNanos": 1_000_000_000},
  }
  data.update(overrides)
  return json.dumps(data).encode()


def test_vision_payload_validation():
  result = parse_xiaoge_vision_payload(vision_payload())
  assert result.left_lane == 0
  assert result.left_blindspot

  for payload in (
    vision_payload(version=2),
    vision_payload(lane={"leftLine": False, "rightLine": 1, "valid": True, "receivedMonoTimeNanos": 1}),
    vision_payload(blindspot={"left": True, "right": 0, "valid": True, "receivedMonoTimeNanos": 1}),
  ):
    with pytest.raises(ValueError):
      parse_xiaoge_vision_payload(payload)


def test_vision_result_merges_lane_type_and_oem_blindspot():
  state = SimpleNamespace(leftLaneLine=24, rightLaneLine=14, leftBlindspot=False, rightBlindspot=True)
  result = parse_xiaoge_vision_payload(vision_payload())

  assert apply_xiaoge_vision_result(state, result, 1_000_000_001)
  assert (state.leftLaneLine, state.rightLaneLine) == (20, 11)
  assert state.leftBlindspot
  assert state.rightBlindspot
  assert xiaoge_blindspot_vision(result, 1_000_000_001) == (True, False)
  assert merge_xiaoge_lane_type(-1, 0) == 0


def test_vision_result_merges_into_existing_cereal_fields_only():
  state = messaging.new_message("carState").carState
  state.leftBlindspot = True
  result = parse_xiaoge_vision_payload(vision_payload())

  apply_xiaoge_vision_result(state, result, 1_000_000_001)

  assert state.leftBlindspot
  assert not state.rightBlindspot


def test_stale_vision_result_does_not_modify_state():
  state = SimpleNamespace(leftLaneLine=24, rightLaneLine=14, leftBlindspot=False, rightBlindspot=False)
  result = XiaogeVisionResult(0, 1, True, 1, True, True, True, 1)

  assert not apply_xiaoge_vision_result(state, result, XIAOGE_LANE_TIMEOUT_NS + 2)
  assert (state.leftLaneLine, state.rightLaneLine, state.leftBlindspot, state.rightBlindspot) == (24, 14, False, False)


def test_vasm_gate_requires_each_side_lane_width_but_not_speed_or_direction(monkeypatch, gate_service, message_transport):
  service = gate_service
  car_state = {"vEgo": 0.0}
  model_meta = {"laneChangeDirection": "left", "laneWidthLeft": 3.2, "laneWidthRight": 2.8}
  now = 10.0
  monkeypatch.setattr(v_asm_server.time, "monotonic", lambda: now)

  def update_gate():
    nonlocal now
    now += 0.05
    message_transport.publish("carState", **car_state)
    message_transport.publish("modelV2", meta=model_meta)
    return service._update_vasm_gate()

  assert update_gate() == ("left", "right")

  model_meta["laneChangeDirection"] = "none"
  car_state["vEgo"] = 100.0
  assert update_gate() == ("left", "right")

  model_meta["laneWidthLeft"] = 1.99
  assert update_gate() == ("right",)

  model_meta["laneWidthRight"] = 1.99
  assert update_gate() == ()
  assert service.vasm_gate["reason"] == "configured lane widths below 2.0 m"


@pytest.mark.parametrize("service_name", ["carState", "modelV2"])
@pytest.mark.parametrize("failure", ["missing", "invalid", "stale"])
def test_vasm_gate_rejects_unavailable_messages(monkeypatch, gate_service, message_transport, service_name, failure):
  service = gate_service
  monkeypatch.setattr(v_asm_server.time, "monotonic", lambda: 10.0)
  data = {"carState": {"vEgo": 20.0}, "modelV2": {"meta": {"laneChangeDirection": "left", "laneWidthLeft": 3.2}}}
  for name, fields in data.items():
    if failure != "missing" or name != service_name:
      message_transport.publish(name, valid=not (failure == "invalid" and name == service_name), **fields)
  if failure == "stale":
    assert service._update_vasm_gate() == ("left",)
    monkeypatch.setattr(v_asm_server.time, "monotonic", lambda: 11.0)
    for name, fields in data.items():
      if name != service_name:
        message_transport.publish(name, **fields)

  assert service._update_vasm_gate() == ()
  assert service.vasm_gate["reason"] == "carState or modelV2 is unavailable"


@pytest.mark.parametrize("age", [-1, 0, XIAOGE_BLINDSPOT_TIMEOUT_NS, XIAOGE_BLINDSPOT_TIMEOUT_NS + 1, XIAOGE_LANE_TIMEOUT_NS + 1])
def test_lane_and_blindspot_expire_independently(age):
  received = 1_000_000_000
  result = XiaogeVisionResult(0, 1, True, received, True, True, True, received)
  state = SimpleNamespace(leftLaneLine=24, rightLaneLine=14, leftBlindspot=False, rightBlindspot=True)

  apply_xiaoge_vision_result(state, result, received + age)

  lanes_fresh = 0 <= age <= XIAOGE_LANE_TIMEOUT_NS
  assert (state.leftLaneLine, state.rightLaneLine) == ((20, 11) if lanes_fresh else (24, 14))
  assert state.leftBlindspot is (0 <= age <= XIAOGE_BLINDSPOT_TIMEOUT_NS)
  assert state.rightBlindspot  # OEM state survives even an expired visual result.


def test_each_visual_blindspot_side_expires_independently():
  received = 10_000_000_000
  state = SimpleNamespace(leftLaneLine=0, rightLaneLine=0, leftBlindspot=False, rightBlindspot=False)
  result = XiaogeVisionResult(
    -1, -1, False, 0, True, True, True, received,
    received - XIAOGE_BLINDSPOT_TIMEOUT_NS - 1, received,
  )

  assert xiaoge_blindspot_vision(result, received) == (False, True)
  apply_xiaoge_vision_result(state, result, received)

  assert not state.leftBlindspot
  assert state.rightBlindspot


@pytest.mark.parametrize("overrides", [
  {"lane_valid": False, "blindspot_valid": False},
  {"lane_received_nanos": 0, "blindspot_received_nanos": 0},
  {"left_lane": -1, "right_lane": -1, "left_blindspot": False, "right_blindspot": False},
])
def test_invalid_and_unknown_results_preserve_vehicle_state(overrides):
  state = SimpleNamespace(leftLaneLine=24, rightLaneLine=14, leftBlindspot=True, rightBlindspot=False)
  result = replace(XiaogeVisionResult(0, 1, True, 1, True, True, True, 1), **overrides)

  assert not apply_xiaoge_vision_result(state, result, 2)
  assert (state.leftLaneLine, state.rightLaneLine, state.leftBlindspot, state.rightBlindspot) == (24, 14, True, False)


def test_default_polygons_can_be_saved_without_editing():
  assert v_asm_server.normalize_config(v_asm_server.DEFAULT_POLYGONS) == v_asm_server.DEFAULT_POLYGONS


def test_lane_snapshot_center_crops_stride_padded_frame():
  width, height, stride = 8, 4, 10
  rows = np.full((height + height // 2 + 2, stride), 255, dtype=np.uint8)
  rows[:height, :width] = np.arange(width, dtype=np.uint8) * 30

  jpeg = VASMService._lane_jpeg_from_nv12(rows.tobytes(), width, height, stride)

  with Image.open(BytesIO(jpeg)) as image:
    assert image.size == (416, 416)
    assert image.mode == "L"
    pixels = np.asarray(image)
  assert 55 <= float(pixels[:, 0].mean()) <= 70
  assert 145 <= float(pixels[:, -1].mean()) <= 160


def test_lane_snapshot_rejects_short_y_plane():
  with pytest.raises(ValueError, match="short NV12 Y plane"):
    VASMService._lane_jpeg_from_nv12(bytes(12), 4, 4, 4)


def test_vision_service_publishes_the_composite_payload(vision_service):
  service = vision_service
  now = time.monotonic_ns()
  service.last_frame_at = service.last_road_frame_at = time.monotonic()
  service.camera_error = service.lane_camera_error = ""
  service.vasm_gate = {"active": True, "side": "left", "eligibleSides": ["left"], "reason": "", "laneWidth": 3.2}
  service.lane_result = {
    "leftLine": 0,
    "rightLine": 1,
    "valid": True,
    "updatedMonoTimeNanos": now,
  }
  service.vasm_result = {
    "left": True, "right": False, "side": "left", "updatedMonoTimeNanos": now,
    "updatedMonoTimeNanosBySide": {"left": now, "right": 0},
  }

  service.publish_vision_result()

  sent = service.sent
  from openpilot.selfdrive.carrot.xiaoge.xiaoge_vision import read_vision
  assert [name for name, _ in sent] == ["xiaogeVision", "customReservedRawData0"]
  control = messaging.log_from_bytes(sent[0][1])
  event = messaging.log_from_bytes(sent[1][1])
  assert event.valid
  result = parse_xiaoge_vision_payload(event.customReservedRawData0)
  assert control.valid and read_vision(control.xiaogeVision) == result
  assert (result.left_lane, result.right_lane, result.left_blindspot, result.right_blindspot) == (0, 1, True, False)
  payload = json.loads(bytes(event.customReservedRawData0))
  assert payload["blindspot"]["side"] == "left"
  assert payload["blindspot"]["valid"]
  assert payload["lane"]["latencyMs"] == 0.0


@pytest.mark.parametrize("invalid_reason", ["gate", "eligibility", "camera", "expired"])
def test_vision_payload_never_reports_unevaluated_blindspot_as_valid(vision_service, invalid_reason):
  service = vision_service
  now = time.monotonic_ns()
  service.last_frame_at = time.monotonic()
  service.camera_error = ""
  service.vasm_gate = {"active": True, "side": "left", "eligibleSides": ["left"], "reason": "", "laneWidth": 3.2}
  service.vasm_result = {
    "left": True, "right": False, "side": "left", "updatedMonoTimeNanos": now,
    "updatedMonoTimeNanosBySide": {"left": now, "right": 0},
  }
  if invalid_reason == "gate":
    service.vasm_gate["active"] = False
  elif invalid_reason == "eligibility":
    service.vasm_gate["eligibleSides"] = ["right"]
  elif invalid_reason == "camera":
    service.camera_error = "camera unavailable"
  else:
    service.vasm_result["updatedMonoTimeNanos"] = now - XIAOGE_BLINDSPOT_TIMEOUT_NS - 1
    service.vasm_result["updatedMonoTimeNanosBySide"]["left"] = service.vasm_result["updatedMonoTimeNanos"]
  service.publish_vision_result()
  event = messaging.log_from_bytes(service.sent[-1][1])
  payload = json.loads(bytes(event.customReservedRawData0))
  assert payload["blindspot"]["valid"] is False
  assert payload["blindspot"]["side"] == ""
  assert payload["blindspot"]["left"] is False


@pytest.fixture
def vision_service(message_transport):
  class FakeParams:
    def __init__(self):
      self.values = {
        "OnnxBsdEnabled": 1,
        "OnnxBsdThreshold": 94,
        "OnnxBsdSmoothingMs": 200,
        "OnnxBsdIntervalMs": 250,
        "OnnxLaneThreshold": 25,
        "OnnxLaneIntervalMs": 400,
      }

    def get(self, name):
      value = self.values.get(name)
      return None if value is None else str(value).encode()

  service = VASMService(v_asm_server.DEFAULT_MODEL_PATH, params=FakeParams())
  assert service.inference.valid, service.inference.error
  assert service.lane_inference.valid, service.lane_inference.error
  message_transport.publish("carState", vEgo=20.0)
  message_transport.publish("modelV2", meta={"laneChangeDirection": "left", "laneWidthLeft": 3.2})
  service.sent = message_transport.sent
  return service


def test_runtime_settings_load_from_and_persist_to_params(vision_service):
  class FakeParams:
    def __init__(self):
      self.values = {
        "OnnxBsdEnabled": 1,
        "OnnxBsdThreshold": 96,
        "OnnxBsdSmoothingMs": 300,
        "OnnxBsdIntervalMs": 350,
        "OnnxLaneThreshold": 40,
        "OnnxLaneIntervalMs": 550,
      }

    def get(self, name):
      value = self.values.get(name)
      return None if value is None else str(value).encode()

    def put_int(self, name, value):
      self.values[name] = value

  params = FakeParams()
  vision_service.params = params
  vision_service._refresh_settings_from_params(force=True)
  assert vision_service.threshold == 0.96
  assert vision_service.smoothing_seconds == 0.30
  assert vision_service.base_interval_seconds == 0.35
  assert vision_service.lane_threshold == 0.40
  assert vision_service.lane_interval_seconds == 0.55

  assert vision_service.bsd_enabled

  vision_service.set_settings({
    "threshold": 0.9,
    "smoothingSeconds": 0.2,
    "baseIntervalSeconds": 0.15,
    "laneThreshold": 0.3,
    "laneIntervalSeconds": 0.45,
  })
  assert params.values == {
    "OnnxBsdEnabled": 1,
    "OnnxBsdThreshold": 90,
    "OnnxBsdSmoothingMs": 200,
    "OnnxBsdIntervalMs": 150,
    "OnnxLaneThreshold": 30,
    "OnnxLaneIntervalMs": 450,
  }


def test_bsd_setting_defaults_off_without_affecting_lane_inference(vision_service):
  vision_service.params.values["OnnxBsdEnabled"] = 0
  vision_service._refresh_settings_from_params(force=True)
  now = time.monotonic()
  now_nanos = time.monotonic_ns()
  vision_service.last_frame_at = now
  vision_service.camera_error = ""
  vision_service.last_road_frame_at = now
  vision_service.lane_camera_error = ""
  vision_service.vasm_gate.update({"active": True, "eligibleSides": ["left"]})
  vision_service.lane_result.update({
    "leftLine": 1,
    "rightLine": 0,
    "valid": True,
    "updatedMonoTimeNanos": now_nanos,
  })
  vision_service.vasm_result["left"] = True
  vision_service.vasm_result["updatedMonoTimeNanosBySide"]["left"] = now_nanos

  status = vision_service.status()

  assert not status["bsdEnabled"]
  assert not status["gate"]["active"]
  assert status["gate"]["reason"] == "visual BSD is disabled"
  assert status["lane"]["resultFresh"]
  assert not status["vehicleSide"]["left"]["valid"]
  assert not status["vehicleSide"]["left"]["active"]
  assert not vision_service.inference.valid
  assert vision_service.inference.net is None

  vision_service.params.values["OnnxBsdEnabled"] = 1
  vision_service._refresh_settings_from_params(force=True)
  assert vision_service.inference.valid
  assert vision_service.inference.net is not None


def test_bsd_parameter_defaults_to_zero():
  assert v_asm_server.PARAM_SETTING_DEFAULTS["OnnxBsdEnabled"] == 0


def test_bsd_model_is_not_loaded_when_disabled_at_startup(monkeypatch, message_transport):
  class FakeParams:
    def get(self, _name):
      return b"0"

  monkeypatch.setattr(v_asm_server.VASMInference, "load", lambda _self: pytest.fail("BSD ONNX must stay unloaded"))
  service = VASMService(v_asm_server.DEFAULT_MODEL_PATH, params=FakeParams())

  assert not service.bsd_enabled
  assert not service.inference.valid
  assert service.inference.net is None
  assert service.lane_inference.valid


def test_legacy_bsd_threshold_accepts_zero_to_hundred_percent(vision_service):
  class FakeParams:
    def get(self, name):
      return b"45" if name == "OnnxBsdThreshold" else None

  vision_service.params = FakeParams()
  vision_service._refresh_settings_from_params(force=True)

  assert vision_service.threshold == 0.45


@pytest.mark.parametrize("stream", ["road", "wide"])
def test_snapshot_waits_for_camera_busy_longer_than_one_second(vision_service, stream):
  service = vision_service
  jpeg = b"fresh snapshot"
  with ThreadPoolExecutor(max_workers=1) as executor:
    pending = executor.submit(service.snapshot, stream)
    deadline = time.monotonic() + 1.0
    while service.snapshot_requests[stream] == 0 and time.monotonic() < deadline:
      time.sleep(0.01)
    assert service.snapshot_requests[stream] == 1
    # A camera worker can spend more than the old one-second timeout in inference.
    time.sleep(1.1)
    with service.snapshot_condition:
      if stream == "road":
        service.last_road_jpeg = jpeg
      else:
        service.last_jpeg = jpeg
      service.snapshot_responses[stream] = service.snapshot_requests[stream]
      service.snapshot_condition.notify_all()
    assert pending.result(timeout=1.0) == jpeg


@pytest.mark.parametrize("stream", ["road", "wide"])
def test_snapshot_timeout_does_not_report_old_image_as_refreshed(monkeypatch, vision_service, stream):
  monkeypatch.setattr(v_asm_server, "SNAPSHOT_TIMEOUT_SECONDS", 0.01)
  vision_service.last_road_jpeg = vision_service.last_jpeg = b"old snapshot"
  assert vision_service.snapshot(stream) is None


@pytest.fixture
def padded_camera_frame():
  width, height, stride = 1344, 760, 1408
  uv_offset = stride * 768
  raw = np.full(2_428_928, 255, dtype=np.uint8)
  raw[:stride * height].reshape(height, stride)[:, :width] = 80
  uv = raw[uv_offset:uv_offset + stride * (height // 2)].reshape(height // 2, stride)
  uv[:, :width:2] = 90
  uv[:, 1:width:2] = 240
  return SimpleNamespace(data=memoryview(raw), width=width, height=height, stride=stride, uv_offset=uv_offset)


@pytest.mark.parametrize("stream", ["road", "wide"])
@pytest.mark.parametrize("initial_disconnect", [False, True])
def test_camera_loop_infers_and_snapshots_padded_allocation(monkeypatch, vision_service, padded_camera_frame, stream, initial_disconnect):
  service = vision_service
  frame = padded_camera_frame
  connect_attempts = 0
  idle_waits = 0

  class FakeClient:
    delivered = False
    polls = 0

    def __init__(self, *_args):
      self.connected = False

    def is_connected(self):
      return self.connected

    def connect(self, _blocking):
      nonlocal connect_attempts
      connect_attempts += 1
      self.connected = connect_attempts > int(initial_disconnect)
      return self.connected

    def recv(self, timeout_ms):
      assert timeout_ms == 0
      self.polls += 1
      if self.polls == 1:
        return None
      if self.delivered:
        service.running = False
        return None
      self.delivered = True
      return frame

  visionipc = ModuleType("msgq.visionipc")
  visionipc.VisionIpcClient = FakeClient
  visionipc.VisionStreamType = SimpleNamespace(VISION_STREAM_ROAD=0, VISION_STREAM_WIDE_ROAD=1)
  monkeypatch.setitem(sys.modules, "msgq.visionipc", visionipc)

  def retry_sleep(seconds):
    nonlocal idle_waits
    if seconds == v_asm_server.CAMERA_POLL_INTERVAL_SECONDS:
      idle_waits += 1
      return
    # Permit the initial offroad connection failure, but not an inference error.
    assert initial_disconnect and connect_attempts == 1
    error = service.lane_camera_error if stream == "road" else service.camera_error
    assert "camera is unavailable" in error

  monkeypatch.setattr(v_asm_server.time, "sleep", retry_sleep)
  service.snapshot_requests[stream] = 1

  if stream == "road":
    service.run_road_camera()
    assert service.lane_inference_count == 1
    assert service.lane_result["valid"], service.lane_result["error"]
    assert service.status()["lane"]["resultFresh"]
    assert service.status()["lane"]["inference"]["threadCpuMs"] >= 0
    assert service.lane_camera_error == ""
    jpeg = service.last_road_jpeg
  else:
    service.run_camera()
    assert service.inference_count == 1
    assert service.status()["inference"]["threadCpuMs"] >= 0
    assert service.status()["vehicleSide"]["left"]["valid"]
    assert not service.status()["vehicleSide"]["right"]["valid"]
    assert service.camera_error == ""
    jpeg = service.last_jpeg
  assert idle_waits == 2  # No frame yet, then the stream stops after the frame.
  assert [name for name, _ in service.sent] == ["xiaogeVision", "customReservedRawData0"]
  event = messaging.log_from_bytes(service.sent[1][1])
  assert event.valid
  parse_xiaoge_vision_payload(event.customReservedRawData0)
  with Image.open(BytesIO(jpeg)) as image:
    assert image.size == ((416, 416) if stream == "road" else (frame.width, frame.height))
    pixels = np.asarray(image)
    if stream == "road":
      assert float(pixels.mean()) == pytest.approx(80, abs=2)
    else:
      # The UV plane encodes red; interpreting padded Y rows as UV changes it.
      assert float(pixels[:, :, 0].mean()) > 240
      assert float(pixels[:, :, 1:].mean()) < 30


@pytest.mark.parametrize("stream", ["road", "wide"])
def test_idle_camera_yields_and_resumes_without_reconnecting(monkeypatch, vision_service, stream):
  """An empty camera must not monopolize the GIL or spin while other work runs."""
  service = vision_service
  received = threading.Event()
  sleeping = threading.Event()
  other_work_done = threading.Event()
  polls = []
  connections = []
  real_sleep = time.sleep

  class IdleClient:
    def __init__(self, *_args):
      pass

    def is_connected(self):
      return True

    def connect(self, blocking):
      connections.append(blocking)
      return True

    def recv(self, timeout_ms):
      polls.append(timeout_ms)
      assert timeout_ms == 0, "native blocking recv holds the GIL"
      received.set()
      return None

  visionipc = ModuleType("msgq.visionipc")
  visionipc.VisionIpcClient = IdleClient
  visionipc.VisionStreamType = SimpleNamespace(VISION_STREAM_ROAD=0, VISION_STREAM_WIDE_ROAD=1)
  monkeypatch.setitem(sys.modules, "msgq.visionipc", visionipc)

  def cooperative_sleep(seconds):
    assert seconds == v_asm_server.CAMERA_POLL_INTERVAL_SECONDS
    assert 0 < seconds <= 0.01
    sleeping.set()
    if len(polls) == 1:
      assert other_work_done.wait(1.0), "camera wait prevented other Python work"
    else:
      service.running = False
    real_sleep(seconds)

  monkeypatch.setattr(v_asm_server.time, "sleep", cooperative_sleep)
  loop = service.run_road_camera if stream == "road" else service.run_camera
  with ThreadPoolExecutor(max_workers=1) as executor:
    future = executor.submit(loop)
    try:
      assert received.wait(1.0)
      assert sleeping.wait(1.0)
      # Status requests can run while either camera has no frame.
      assert not service.status()["camera"]["available"]
      other_work_done.set()
      future.result(timeout=1.0)
    finally:
      service.running = False
      other_work_done.set()
  assert polls == [0, 0]
  assert connections == [False]


def test_wide_camera_skips_bsd_inference_when_disabled(monkeypatch, vision_service, padded_camera_frame):
  service = vision_service
  service.params.values["OnnxBsdEnabled"] = 0
  service._refresh_settings_from_params(force=True)
  service.running = True
  published = []
  monkeypatch.setattr(service, "publish_vision_result", lambda: published.append(True))
  monkeypatch.setattr(service, "_update_vasm_gate", lambda: pytest.fail("BSD gate must not run while disabled"))
  monkeypatch.setattr(service.inference, "update", lambda *_args: pytest.fail("BSD ONNX must not run while disabled"))

  class FakeClient:
    def __init__(self, *_args):
      pass

    def is_connected(self):
      return True

    def connect(self, _blocking):
      return True

    def recv(self, timeout_ms):
      assert timeout_ms == 0
      service.running = False
      return padded_camera_frame

  visionipc = ModuleType("msgq.visionipc")
  visionipc.VisionIpcClient = FakeClient
  visionipc.VisionStreamType = SimpleNamespace(VISION_STREAM_ROAD=0, VISION_STREAM_WIDE_ROAD=1)
  monkeypatch.setitem(sys.modules, "msgq.visionipc", visionipc)

  service.vasm_result["left"] = True
  service.vasm_result["updatedMonoTimeNanosBySide"]["left"] = time.monotonic_ns()
  service.run_camera()

  assert service.inference_count == 0
  assert service.vasm_result["left"] is False
  assert service.vasm_result["updatedMonoTimeNanosBySide"]["left"] == 0
  assert published == [True]


def test_road_camera_lane_inference_continues_when_bsd_disabled(monkeypatch, vision_service, padded_camera_frame):
  service = vision_service
  service.params.values["OnnxBsdEnabled"] = 0
  service._refresh_settings_from_params(force=True)
  service.running = True

  class FakeClient:
    delivered = False

    def __init__(self, *_args):
      pass

    def is_connected(self):
      return True

    def connect(self, _blocking):
      return True

    def recv(self, timeout_ms):
      assert timeout_ms == 0
      if self.delivered:
        service.running = False
        return None
      self.delivered = True
      return padded_camera_frame

  visionipc = ModuleType("msgq.visionipc")
  visionipc.VisionIpcClient = FakeClient
  visionipc.VisionStreamType = SimpleNamespace(VISION_STREAM_ROAD=0, VISION_STREAM_WIDE_ROAD=1)
  monkeypatch.setitem(sys.modules, "msgq.visionipc", visionipc)
  monkeypatch.setattr(v_asm_server.time, "sleep", lambda _seconds: None)

  service.run_road_camera()

  assert service.lane_inference_count == 1
  assert service.lane_result["valid"]
  assert service.inference_count == 0


def test_initial_status_does_not_report_clear_blindspots(vision_service):
  status = vision_service.status()
  assert not status["camera"]["available"]
  assert not status["lane"]["resultFresh"]
  assert not status["vehicleSide"]["left"]["valid"]
  assert not status["vehicleSide"]["right"]["valid"]


@pytest.mark.parametrize("failure", ["camera_error", "camera_stale", "inference_stale", "gate_closed", "side_changed"])
def test_status_invalidates_results_after_camera_or_inference_stops(monkeypatch, vision_service, failure):
  service = vision_service
  monkeypatch.setattr(v_asm_server.time, "monotonic", lambda: 10.0)
  monkeypatch.setattr(v_asm_server.time, "monotonic_ns", lambda: 10_000_000_000)
  service.last_frame_at = service.last_road_frame_at = 10.0
  service.camera_error = service.lane_camera_error = ""
  service.vasm_gate = {"active": True, "side": "left", "eligibleSides": ["left"]}
  service.vasm_result = {
    "left": False, "right": False, "side": "left", "updatedMonoTimeNanos": 10_000_000_000,
    "updatedMonoTimeNanosBySide": {"left": 10_000_000_000, "right": 0},
  }
  service.lane_result.update(valid=True, leftLine=1, rightLine=0, updatedMonoTimeNanos=10_000_000_000)
  assert service.status()["vehicleSide"]["left"]["valid"]
  assert service.status()["lane"]["resultFresh"]

  if failure == "camera_error":
    service.camera_error = service.lane_camera_error = "invalid camera frame"
  elif failure == "camera_stale":
    service.last_frame_at = service.last_road_frame_at = 7.0
  elif failure == "inference_stale":
    service.vasm_result["updatedMonoTimeNanos"] = 8_000_000_000
    service.vasm_result["updatedMonoTimeNanosBySide"]["left"] = 8_000_000_000
    service.lane_result["updatedMonoTimeNanos"] = 5_000_000_000
  elif failure == "gate_closed":
    service.vasm_gate["active"] = False
    service.vasm_gate["eligibleSides"] = []
  else:
    service.vasm_gate["side"] = "right"
    service.vasm_gate["eligibleSides"] = ["right"]

  status = service.status()
  assert not status["vehicleSide"]["left"]["valid"]
  assert not status["vehicleSide"]["right"]["valid"]
  if failure in ("camera_error", "camera_stale", "inference_stale"):
    assert not status["lane"]["resultFresh"]
  if failure in ("camera_error", "camera_stale"):
    assert not status["camera"]["available"]
    assert not status["lane"]["cameraAvailable"]


def test_bsd_refresh_serializes_reads_and_model_lifecycle(vision_service):
  service = vision_service
  first_read = threading.Event()
  release_read = threading.Event()
  second_started = threading.Event()
  second_read = threading.Event()
  original_get = service.params.get

  def get(name):
    value = original_get(name)
    if name == "OnnxBsdEnabled":
      if not first_read.is_set():
        first_read.set()
        assert release_read.wait(5)
      else:
        second_read.set()
    return value

  service.params.get = get
  def refresh_disabled():
    second_started.set()
    service._refresh_settings_from_params(force=True)

  with ThreadPoolExecutor(max_workers=2) as pool:
    first = pool.submit(service._refresh_settings_from_params, True)
    try:
      assert first_read.wait(5)
      service.params.values["OnnxBsdEnabled"] = 0
      second = pool.submit(refresh_disabled)
      assert second_started.wait(5)
      assert not second_read.wait(0.1), "concurrent refresh read stale settings"
    finally:
      release_read.set()
    first.result(timeout=5)
    second.result(timeout=5)
  assert not service.bsd_enabled
  assert service.inference.net is None
  assert not service.inference.valid


def test_bsd_toggle_clears_results_before_any_new_camera_frame(vision_service):
  service = vision_service
  now = time.monotonic_ns()
  service.last_frame_at = time.monotonic()
  service.camera_error = ""
  service.vasm_gate.update(active=True, eligibleSides=["left"])
  service.vasm_result.update(left=True, side="left", updatedMonoTimeNanos=now,
                             updatedMonoTimeNanosBySide={"left": now, "right": 0})
  service.followup_until["left"] = time.monotonic() + 1
  for enabled in (0, 1):
    service.params.values["OnnxBsdEnabled"] = enabled
    service._refresh_settings_from_params(force=True)
    assert not service.status()["vehicleSide"]["left"]["valid"]
    assert not service.vasm_result["left"]
    assert service.vasm_result["updatedMonoTimeNanosBySide"]["left"] == 0
    assert service.followup_until["left"] == 0
    assert service.lane_inference.valid


def test_bsd_drops_camera_work_from_before_a_toggle(monkeypatch, vision_service, padded_camera_frame):
  service = vision_service
  service.running = True
  monkeypatch.setattr(service.inference, "update", lambda *_args: pytest.fail("old-generation frame must be discarded"))

  def toggle_during_gate():
    for enabled in (0, 1):
      service.params.values["OnnxBsdEnabled"] = enabled
      service._refresh_settings_from_params(force=True)
    service.running = False
    return ["left"]

  monkeypatch.setattr(service, "_update_vasm_gate", toggle_during_gate)
  client = SimpleNamespace(is_connected=lambda: True, connect=lambda _blocking: True,
                           recv=lambda timeout_ms: padded_camera_frame)
  visionipc = ModuleType("msgq.visionipc")
  visionipc.VisionIpcClient = lambda *_args: client
  visionipc.VisionStreamType = SimpleNamespace(VISION_STREAM_WIDE_ROAD=1)
  monkeypatch.setitem(sys.modules, "msgq.visionipc", visionipc)
  service.run_camera()
  assert service.inference_count == 0
  assert service.vasm_result["updatedMonoTimeNanos"] == 0
