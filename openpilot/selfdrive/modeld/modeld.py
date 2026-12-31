#!/usr/bin/env python3
import os
from functools import partial
os.environ['GMMU'] = '0' # for usbgpu fast loading, noop for qcom
from tinygrad.tensor import Tensor
import time
import threading
import numpy as np
import openpilot.cereal.messaging as messaging
from openpilot.cereal import car, log
from openpilot.cereal.messaging import PubMaster, SubMaster
from msgq.visionipc import VisionIpcClient, VisionStreamType, VisionBuf
from opendbc.car.car_helpers import get_demo_car_params
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.modeld.egpu_events import log_event
from openpilot.common.runtime_diagnostics import PhaseTiming, RuntimeDiagnostics
from openpilot.common.params import Params
from openpilot.common.stopping_params import get_stopping_speed
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import config_realtime_process, DT_MDL
from openpilot.common.transformations.camera import DEVICE_CAMERAS
from openpilot.system.camerad.cameras.nv12_info import get_nv12_info
from openpilot.common.transformations.model import get_warp_matrix
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
from openpilot.selfdrive.carrot.lane_type import marking as lane_marking
from openpilot.selfdrive.controls.lib.desire_lib.boundary_observer import BoundaryObserver
from openpilot.selfdrive.controls.lib.desire_lib.tesla_turn import turn_signal_context
from openpilot.selfdrive.controls.lib.drive_helpers import get_accel_from_plan, smooth_value, get_curvature_from_plan
from openpilot.selfdrive.modeld.parse_model_outputs import Parser
from openpilot.selfdrive.modeld.compile_modeld import make_input_queues, WARP_INPUTS, POLICY_INPUTS
from openpilot.selfdrive.modeld.fill_model_msg import fill_model_msg, fill_driving_model_data, fill_pose_msg, PublishState, prepare_model_layout
from openpilot.common.file_chunker import open_file_chunked
from openpilot.selfdrive.modeld.camera_sync import FrameMeta
from openpilot.selfdrive.modeld.camera_gap import CameraGapTrace
from openpilot.selfdrive.modeld.parallax import policy as parallax
from openpilot.selfdrive.modeld.constants import ModelConstants, Plan
from openpilot.selfdrive.navigation.map_client import MapInput
from openpilot.selfdrive.modeld.signal_shadow import ShadowClient
from openpilot.selfdrive.modeld.helpers import (get_tg_input_devices, load_oob, modeld_pkl_path,
                                                refresh_usbgpu_device_cache, select_vision_streams, usbgpu_compiled_path,
                                                usbgpu_pcie_not_ready, usbgpu_present, wait_for_usbgpu_present)

PROCESS_NAME = "openpilot.selfdrive.modeld.modeld"
SEND_RAW_PRED = os.getenv('SEND_RAW_PRED')
SIMULATION = os.getenv('SIMULATION') == '1'

LAT_SMOOTH_SECONDS = 0.0
LONG_SMOOTH_SECONDS = 0.3
MIN_LAT_CONTROL_SPEED = 0.3
USBGPU_MODEL_LOAD_TIMEOUT = 120
USBGPU_DISCOVERY_GRACE_SECONDS = 5.0
USBGPU_DISCOVERY_POLL_INTERVAL = 0.1
USBGPU_INIT_ATTEMPTS = 6
USBGPU_PRECOMPILED_INIT_ATTEMPTS = 2
USBGPU_INIT_RETRY_INTERVAL = 2.0
USBGPU_TMUX_ERROR_REASON = "egpu_error"


def queue_usbgpu_error_tmux(params: Params, context: str) -> bool:
  """Request one tmux capture without replacing another pending diagnostic."""
  try:
    pending_reason = params.get("CarrotException")
    if isinstance(pending_reason, bytes):
      pending_reason = pending_reason.decode("utf-8", errors="ignore")
    if pending_reason in (None, ""):
      params.put("CarrotException", USBGPU_TMUX_ERROR_REASON)
      cloudlog.warning(f"queued {USBGPU_TMUX_ERROR_REASON} tmux capture: {context}")
      return True
    if pending_reason == USBGPU_TMUX_ERROR_REASON:
      return True
    cloudlog.warning(
      f"did not replace pending CarrotException={pending_reason!r} with "
      f"{USBGPU_TMUX_ERROR_REASON}: {context}"
    )
  except Exception:
    cloudlog.exception(f"failed to queue {USBGPU_TMUX_ERROR_REASON} tmux capture: {context}")
  return False


def get_lat_smooth_seconds_dynamic(model_output: dict[str, np.ndarray],
                                   base_lat_smooth_seconds: float) -> tuple[float, float, float]:
  if base_lat_smooth_seconds <= 0.0:
    return 0.0, 0.0, 0.0

  try:
    y_std_1s = float(model_output['plan_stds'][0, 10, Plan.POSITION, 1])
  except Exception:
    y_std_1s = 0.0

  extra_smooth_seconds = float(np.interp(y_std_1s, [0.15, 0.25], [0.0, base_lat_smooth_seconds * 2]))

  dynamic_lat_smooth_seconds = float(np.clip(base_lat_smooth_seconds + extra_smooth_seconds, 0.0, 0.60))

  return dynamic_lat_smooth_seconds, y_std_1s, extra_smooth_seconds


def get_action_from_model(model_output: dict[str, np.ndarray], prev_action: log.ModelDataV2.Action,
                          lat_action_t: float, long_action_t: float, v_ego: float, lat_smooth_seconds: float, vEgoStopping: float) -> log.ModelDataV2.Action:
  plan = model_output['plan'][0]
  desired_accel, should_stop, _, desired_velocity_now = get_accel_from_plan(plan[:,Plan.VELOCITY][:,0],
                                                   plan[:,Plan.ACCELERATION][:,0],
                                                   ModelConstants.T_IDXS,
                                                   action_t=long_action_t,
                                                   vEgoStopping=vEgoStopping)
  if 'action' not in model_output:
    #plan = model_output['plan'][0]
    #desired_accel, should_stop = get_accel_from_plan(plan[:,Plan.VELOCITY][:,0],
    #                                                 plan[:,Plan.ACCELERATION][:,0],
    #                                                 ModelConstants.T_IDXS,
    #                                                 action_t=long_action_t)
    desired_curvature = get_curvature_from_plan(plan[:,Plan.T_FROM_CURRENT_EULER][:,2],
                                                plan[:,Plan.ORIENTATION_RATE][:,2],
                                                ModelConstants.T_IDXS,
                                                v_ego,
                                                lat_action_t)
  else:
    desired_accel = model_output['action'][0,1]
    desired_curvature = model_output['action'][0,0] / (max(2.5, v_ego))**2
    #should_stop = (v_ego < 0.3 and desired_accel < 0.1)
  desired_accel = smooth_value(desired_accel, prev_action.desiredAcceleration, LONG_SMOOTH_SECONDS)
  desired_velocity_now = smooth_value(desired_velocity_now, prev_action.desiredVelocity, LONG_SMOOTH_SECONDS)

  if v_ego > MIN_LAT_CONTROL_SPEED:
    desired_curvature = smooth_value(desired_curvature, prev_action.desiredCurvature, lat_smooth_seconds)
  else:
    desired_curvature = prev_action.desiredCurvature

  return log.ModelDataV2.Action(desiredCurvature=float(desired_curvature),
                                desiredAcceleration=float(desired_accel),
                                shouldStop=bool(should_stop),
                                desiredVelocity=float(desired_velocity_now))

class ModelState:
  prev_desire: np.ndarray  # for tracking the rising edge of the pulse

  def __init__(self, cam_w: int, cam_h: int, usbgpu: bool, pkl_path=None, *, enable_shadow=True):
    input_devices = get_tg_input_devices(PROCESS_NAME, usbgpu)
    self.WARP_DEV, self.QUEUE_DEV = input_devices['WARP_DEV'], input_devices['QUEUE_DEV']
    jits = load_oob(open_file_chunked(pkl_path or modeld_pkl_path(usbgpu)))
    metadata = jits['metadata']
    self.input_shapes = metadata['input_shapes']
    self.vision_input_names = [k for k in self.input_shapes if 'img' in k]
    self.output_slices = metadata['output_slices']

    self.prev_desire = np.zeros(ModelConstants.DESIRE_LEN, dtype=np.float32)
    self.usbgpu = usbgpu

    self.frame_skip = ModelConstants.MODEL_RUN_FREQ // ModelConstants.MODEL_CONTEXT_FREQ
    self.input_queues, self.npy = make_input_queues(self.input_shapes, self.frame_skip, device=self.QUEUE_DEV)
    self.full_frames: dict[str, Tensor] = {}
    self._blob_cache: dict[int, Tensor] = {}
    self.parser = Parser()
    self.frame_buf_params = {k: get_nv12_info(cam_w, cam_h) for k in ('img', 'big_img')}
    self.run_policy = jits['run_policy']
    self.warp = jits[(cam_w,cam_h)]
    self.signal_shadow = ShadowClient.optional(modeld_pkl_path(False).parent / 'driving_supercombo.onnx') if enable_shadow and not usbgpu else None

  def slice_outputs(self, model_outputs: np.ndarray, output_slices: dict[str, slice]) -> dict[str, np.ndarray]:
    parsed_model_outputs = {k: model_outputs[np.newaxis, v] for k,v in output_slices.items()}
    return parsed_model_outputs

  def reset(self):
    # Returning from a recovered external model must not reuse old local history.
    self.prev_desire[:] = 0
    for array in self.npy.values():
      array[:] = 0
    for name, tensor in self.input_queues.items():
      if name.endswith('_q'):
        tensor._buffer().copyin(memoryview(bytearray(tensor.numel() * tensor.dtype.itemsize)))

  def run(self, bufs: dict[str, VisionBuf], transforms: dict[str, np.ndarray],
          inputs: dict[str, np.ndarray], prepare_only: bool) -> dict[str, np.ndarray] | None:
    for key in bufs.keys():
      stride, y_height, uv_height, yuv_size = self.frame_buf_params[key]
      frame_data = np.frombuffer(bufs[key].data, dtype=np.uint8)
      if self.WARP_DEV.split(':', 1)[0] in ('CUDA', 'NV'):
        # VisionIPC buffers are host memory on discrete GPUs. from_blob would
        # incorrectly treat their address as a GPU pointer and fault.
        uv_offset = stride * y_height
        if len(frame_data) != yuv_size or bufs[key].stride != stride or bufs[key].uv_offset != uv_offset:
          # PC camera sources may provide tightly packed NV12. Convert them to
          # the Venus layout expected by the compiled model warp.
          src_stride = bufs[key].stride
          src_uv_offset = bufs[key].uv_offset
          packed_frame = np.zeros(yuv_size, dtype=np.uint8)
          src_y_height = min(bufs[key].height, src_uv_offset // src_stride)
          src_uv_height = min(bufs[key].height // 2, max(0, len(frame_data) - src_uv_offset) // src_stride)
          copy_width = min(bufs[key].width, src_stride, stride)
          src_y = frame_data[:src_stride * src_y_height].reshape(src_y_height, src_stride)
          src_uv = frame_data[src_uv_offset:src_uv_offset + src_stride * src_uv_height].reshape(src_uv_height, src_stride)
          dst_y = packed_frame[:uv_offset].reshape(y_height, stride)
          dst_uv = packed_frame[uv_offset:uv_offset + stride * uv_height].reshape(uv_height, stride)
          dst_y[:src_y_height, :copy_width] = src_y[:, :copy_width]
          dst_uv[:src_uv_height, :copy_width] = src_uv[:, :copy_width]
          frame_data = packed_frame
        self.full_frames[key] = Tensor(frame_data, device=self.WARP_DEV).realize()
      else:
        ptr = frame_data.ctypes.data
        # Integrated GPUs can access the VisionIPC ringbuffer directly.
        cache_key = (key, ptr)
        if cache_key not in self._blob_cache:
          self._blob_cache[cache_key] = Tensor.from_blob(ptr, (yuv_size,), dtype='uint8', device=self.WARP_DEV)
        self.full_frames[key] = self._blob_cache[cache_key]

    # Model decides when action is completed, so desire input is just a pulse triggered on rising edge
    inputs['desire_pulse'][0] = 0
    self.npy['desire'][:] = np.where(inputs['desire_pulse'] - self.prev_desire > .99, inputs['desire_pulse'], 0)
    self.prev_desire[:] = inputs['desire_pulse']
    self.npy['traffic_convention'][:] = inputs['traffic_convention']
    self.npy['action_t'][:] = inputs['action_t']
    self.npy['tfm'][:,:] = transforms['img'][:,:]
    self.npy['big_tfm'][:,:] = transforms['big_img'][:,:]

    warped = self.warp(**{k: self.input_queues[k] for k in WARP_INPUTS}, frame=self.full_frames['img'], big_frame=self.full_frames['big_img'])

    if prepare_only:
      return None

    outs, = self.run_policy(
      **{k: self.input_queues[k] for k in POLICY_INPUTS if k in self.input_queues}, warped=warped
    )
    model_output = outs.numpy()[0]
    shadow_payload = self.signal_shadow.capture(model_output, self.npy) if self.signal_shadow is not None else None
    if self.usbgpu and not np.all(np.isfinite(model_output)):
      raise RuntimeError("eGPU model output is not finite")
    outputs_dict = self.parser.parse_outputs(self.slice_outputs(model_output, self.output_slices))
    self.npy['prev_feat'][:] = model_output[self.output_slices['hidden_state']]

    if SEND_RAW_PRED:
      outputs_dict['raw_pred'] = model_output.copy()
    if shadow_payload is not None:
      outputs_dict['_signal_shadow'] = shadow_payload
    return outputs_dict


def main(demo=False):
  cloudlog.warning("modeld init")

  params = Params()
  usbgpu_pkl_path = usbgpu_compiled_path()
  _compiled = usbgpu_pkl_path is not None
  _hardware_seen = params.get_bool("UsbGpuHardwareSeen")
  _present = usbgpu_present()
  if not _present and _compiled and _hardware_seen:
    cloudlog.warning(
      f"eGPU USB not present at modeld start; waiting up to {USBGPU_DISCOVERY_GRACE_SECONDS:.1f}s for SuperSpeed enumeration"
    )
    _present = wait_for_usbgpu_present(USBGPU_DISCOVERY_GRACE_SECONDS, USBGPU_DISCOVERY_POLL_INTERVAL)
    if _present:
      cloudlog.warning("eGPU USB enumerated during startup grace period")
    else:
      cloudlog.warning("eGPU USB still absent after startup grace period; using internal model")
  _startup_failed = params.get_bool("UsbGpuStartupFailed")
  USBGPU = _present and _compiled and not _startup_failed
  cloudlog.warning(f"usbgpu present: {_present}, compiled: {_compiled}, startup_failed: {_startup_failed}, requested: {USBGPU}")
  params.put_bool("UsbGpuPresent", _present)
  if _present or _compiled:
    params.put_bool("UsbGpuHardwareSeen", True)
  params.put_bool("UsbGpuCompiled", _compiled)
  params.put_bool("UsbGpuLoading", USBGPU)
  params.put_bool("UsbGpuActive", False)
  if _present and (not _compiled or _startup_failed):
    queue_usbgpu_error_tmux(params, "USB present but eGPU model unavailable at startup")
  use_wide_camera = bool(params.get("UseWideCamera", return_default=True))

  config_realtime_process(7, 54)

  # visionipc clients
  while True:
    available_streams = VisionIpcClient.available_streams("camerad", block=False)
    vipc_client_main_stream, use_extra_client = select_vision_streams(
      available_streams,
      VisionStreamType.VISION_STREAM_ROAD,
      VisionStreamType.VISION_STREAM_WIDE_ROAD,
      use_wide_camera,
    )
    if vipc_client_main_stream is not None:
      break
    time.sleep(.1)

  main_wide_camera = vipc_client_main_stream == VisionStreamType.VISION_STREAM_WIDE_ROAD
  vipc_client_main = VisionIpcClient("camerad", vipc_client_main_stream, True)
  vipc_client_extra = VisionIpcClient("camerad", VisionStreamType.VISION_STREAM_WIDE_ROAD, False)
  cloudlog.warning(f"vision stream set up, use_wide_camera: {use_wide_camera}, main_wide_camera: {main_wide_camera}, use_extra_client: {use_extra_client}")

  while not vipc_client_main.connect(False):
    time.sleep(0.1)
  while use_extra_client and not vipc_client_extra.connect(False):
    time.sleep(0.1)

  cloudlog.warning(f"connected main cam with buffer size: {vipc_client_main.buffer_len} ({vipc_client_main.width} x {vipc_client_main.height})")
  if use_extra_client:
    cloudlog.warning(f"connected extra cam with buffer size: {vipc_client_extra.buffer_len} ({vipc_client_extra.width} x {vipc_client_extra.height})")

  st = time.monotonic()
  cloudlog.warning("loading model")
  model = None
  usbgpu_model_loaded = False
  if USBGPU:
    usbgpu_model = None
    precompiled = usbgpu_pkl_path.name == 'model.pkl' and (usbgpu_pkl_path.parent / 'installed.json').is_file()
    # Repeatedly reloading the same large PKL cannot repair a persistently down
    # PCIe link. One retry allows delayed readiness, then start the internal model.
    init_attempts = USBGPU_PRECOMPILED_INIT_ATTEMPTS if precompiled else USBGPU_INIT_ATTEMPTS

    def load_usbgpu_model():
      nonlocal usbgpu_model
      for attempt in range(1, init_attempts + 1):
        try:
          if precompiled:
            from openpilot.selfdrive.modeld.precompiled_runner import PrecompiledModelState
            usbgpu_model = PrecompiledModelState(vipc_client_main.width, vipc_client_main.height, usbgpu_pkl_path)
          else:
            usbgpu_model = ModelState(vipc_client_main.width, vipc_client_main.height, True, usbgpu_pkl_path)
          return
        except Exception as exc:
          if usbgpu_pcie_not_ready(exc) and attempt < init_attempts:
            cloudlog.warning(f"eGPU PCIe link not ready; retrying ({attempt}/{init_attempts}): {exc!r}")
            time.sleep(USBGPU_INIT_RETRY_INTERVAL)
            refresh_usbgpu_device_cache()
            continue
          cloudlog.exception("eGPU model load failed")
          queue_usbgpu_error_tmux(params, "model load failed")
          return

    loader = threading.Thread(target=load_usbgpu_model, name="usbgpu-model-loader", daemon=True)
    loader.start()
    loader.join(USBGPU_MODEL_LOAD_TIMEOUT)
    if loader.is_alive():
      cloudlog.error(f"eGPU model load timed out after {USBGPU_MODEL_LOAD_TIMEOUT}s")
      queue_usbgpu_error_tmux(params, "model load timed out")
      params.put_bool("UsbGpuStartupFailed", True)
      params.put_bool("UsbGpuLoading", False)
      # A Python thread cannot be stopped safely. Terminate modeld so the
      # process restart releases every tinygrad/libusb resource, then use the
      # internal model for the rest of this ignition cycle.
      raise RuntimeError("eGPU model loader did not terminate")
    model = usbgpu_model
    if model is None:
      params.put_bool("UsbGpuStartupFailed", True)
    usbgpu_model_loaded = model is not None
    params.put_bool("UsbGpuActive", usbgpu_model_loaded)

  # Keep the internal-GPU model ready so a USB disconnect or runtime error does
  # not take modeld down while driving.
  phase_start = time.monotonic()
  # A standby model must not spawn a separate experimental ONNX observer that
  # receives no live samples. Keep standby inference/warmup and fallback intact;
  # optional comparison remains available when internal inference starts active.
  from openpilot.selfdrive.modeld.internal_model import load as load_internal
  small_model = load_internal(vipc_client_main.width, vipc_client_main.height, ModelState,
                              enable_shadow=not usbgpu_model_loaded) if model is None or USBGPU else None
  if usbgpu_model_loaded:
    from openpilot.selfdrive.modeld.internal_model_warmup import warm_internal_model_from_camera
    warm_internal_model_from_camera(small_model, vipc_client_main)
  cloudlog.warning("model startup internal model: %.3fs, loaded=%s", time.monotonic() - phase_start, small_model is not None)
  if model is None:
    model = small_model
  # Keep the existing eGPU selection unchanged. A separate USB owner handles
  # external computers and late server startup through the selected Jetlink model.
  if not USBGPU and os.path.isfile('/AGNOS'):
    phase_start = time.monotonic()
    adapter_ready = False
    try:
      from openpilot.selfdrive.modeld.jetlink.model import JoiningModel
      model = JoiningModel(model, vipc_client_main.width, vipc_client_main.height)
      adapter_ready = True
    except Exception:
      cloudlog.exception('Jetlink camera adapter unavailable; retaining internal model')
    cloudlog.warning("model startup Jetlink wrapper: %.3fs, created=%s", time.monotonic() - phase_start, adapter_ready)
  # Loading is not complete until the first model result is published. The
  # first eGPU execution can spend several seconds initializing queues/kernels
  # after the PKL has loaded; clearing this here causes a false commIssue while
  # modelV2 and its downstream services are still waiting for their first data.
  usbgpu_startup_pending = usbgpu_model_loaded
  egpu_recovery = None
  internal_needs_reset = False
  if usbgpu_model_loaded and precompiled:
    from openpilot.selfdrive.modeld.egpu_recovery import EgpuRecovery
    try:
      egpu_recovery = EgpuRecovery(usbgpu_pkl_path, vipc_client_main.width, vipc_client_main.height)
    except Exception:
      cloudlog.exception('eGPU background recovery unavailable')
  if not usbgpu_startup_pending:
    params.put_bool("UsbGpuLoading", False)
  cloudlog.warning(f"models loaded in {time.monotonic() - st:.1f}s, modeld starting")

  # messaging
  pm = PubMaster(["modelV2", "drivingModelData", "cameraOdometry"])
  parallax_enabled = parallax.prepare(cloudlog)
  if parallax_enabled:
    from openpilot.selfdrive.modeld.parallax.sensors import Sensors
    from openpilot.selfdrive.modeld.jetlink.noo_readout import apply_readout
    from openpilot.selfdrive.modeld.lane_assist import LaneAssist, Switch as LaneAssistSwitch
    px_sensors = Sensors(messaging, cloudlog)
    lane_assist = LaneAssist()
    lane_switch = LaneAssistSwitch(params)
  extra_services = ["controlsState"] if parallax_enabled else []
  sm = SubMaster(["deviceState", "carState", "roadCameraState", "liveCalibration", "driverMonitoringState", "carControl",
                  "selfdriveState", "livePose", "liveDelay", "carrotMan", "radarState", "navInstructionCarrot", "navRoute",
                  "customReservedRawData2", *extra_services])

  publish_state = PublishState()
  params = Params()

  # setup filter to track dropped frames
  frame_dropped_filter = FirstOrderFilter(0., 10., 1. / ModelConstants.MODEL_RUN_FREQ)
  frame_id = 0
  last_vipc_frame_id = 0
  run_count = 0

  model_transform_main = np.zeros((3, 3), dtype=np.float32)
  model_transform_extra = np.zeros((3, 3), dtype=np.float32)
  live_calib_seen = calib_done = False
  buf_main, buf_extra = None, None
  meta_main = FrameMeta()
  meta_extra = FrameMeta()


  if demo:
    CP = get_demo_car_params()
  else:
    CP = messaging.log_from_bytes(params.get("CarParams", block=True), car.CarParams)
  cloudlog.info("modeld got CarParams: %s", CP.brand)

  # TODO this needs more thought, use .2s extra for now to estimate other delays
  # TODO Move smooth seconds to action function
  lat_delay = CP.steerActuatorDelay + .2 + LAT_SMOOTH_SECONDS
  long_delay = CP.longitudinalActuatorDelay + LONG_SMOOTH_SECONDS
  prev_action = log.ModelDataV2.Action()

  from opendbc.car.tesla.values import TeslaFlags
  from openpilot.selfdrive.car.voice_indicator import native_indicator
  # kick_supported (carrot-wip's CANFD_BLINKER_KICK lease) is not passed on this branch: our Kick has its own path
  DH = DesireHelper(fingerprint=CP.carFingerprint, native_voice_signal=native_indicator(CP) is not None,
                    tesla_auto_signals=CP.brand == "tesla" and bool(CP.flags & TeslaFlags.AUTO_TURN_SIGNALS),
                    boundary_indicator_supported=not CP.passive)
  boundary_observer = BoundaryObserver(cloudlog.event) if DH.boundary_indicator_supported else None
  nav_input = MapInput()
  from openpilot.selfdrive.modeld.parallax.ready import publish_forecast


  frame = 0
  custom_lat_delay = 0.0
  lat_smooth_seconds = LAT_SMOOTH_SECONDS
  vEgoStopping = get_stopping_speed(params)
  camera_yaw_trim_deg = params.get_float("CameraYawTrimDeg") * 0.01
  lat_delay_dynamic = lat_smooth_seconds
  diagnostics = RuntimeDiagnostics('modeld', cloudlog.event, peak_metric='postprocess_ms')
  post = PhaseTiming()
  from openpilot.common.control_io import ControlIO, Tuning
  from openpilot.selfdrive.modeld.device_status import DeviceStatus

  io = ControlIO()
  DH.bind_cereal(io)
  if hasattr(model, 'bind_io'):
    model.bind_io(io)
  DH.params = Tuning(io, DH.params, ints=('LaneChangeNeedTorque', 'LaneChangeBsd', 'LaneLineCheck', 'BlinkerLatchedTurn'),
                     floats=('LaneChangeDelay',), bools=('LaneChangeLeverWait',), interval=1.)
  params = Tuning(io, params, live_ints=('CarrotCruiseMode',), live=('AlwaysLateral',),
                  floats=('SteerActuatorDelay', 'LatSmoothSec', 'LongActuatorDelay', 'VEgoStopping', 'CameraYawTrimDeg'),
                  interval=1.)
  io.start()
  status_poll = DeviceStatus(Params, usbgpu_present, usbgpu_compiled_path)
  camera_gap = CameraGapTrace(cloudlog.event)
  while True:
    loop_start, cpu_start = time.monotonic(), time.thread_time()
    frame += 1
    if frame % 100 == 0:
      params.begin_frame()
      DH.params.begin_frame()
      custom_lat_delay = params.get_float("SteerActuatorDelay") * 0.01
      lat_smooth_seconds = params.get_float("LatSmoothSec") * 0.01
      long_delay = params.get_float("LongActuatorDelay")*0.01
      vEgoStopping = get_stopping_speed(params)
      camera_yaw_trim_deg = params.get_float("CameraYawTrimDeg") * 0.01
      status_poll.request()

    receive_start = time.monotonic()
    receive_cpu = time.thread_time()
    frames = camera_gap.receive(vipc_client_main, vipc_client_extra if use_extra_client else None)
    if frames is None:
      cloudlog.debug("camera pair unavailable or out of sync")
      continue
    buf_main, meta_main, buf_extra, meta_extra = frames

    camera_ready = time.monotonic()
    pre_receive_ms = (receive_start - loop_start) * 1000
    camera_recv_ms = (camera_ready - receive_start) * 1000
    pre_cpu_ms = (receive_cpu - cpu_start) * 1000
    recv_cpu_ms = (time.thread_time() - receive_cpu) * 1000
    polls, usb_ms, manifest_ms, poll_ms, poll_errors = status_poll.sample
    sm.update(0)
    if sm.updated['customReservedRawData2']:
      # CcncLaneTypeDetection recogniser (HDA1 CCNC): its yellow blocks lane changes like the camera's (DesireHelper)
      try:
        DH.lane_marking = lane_marking.parse(bytes(sm['customReservedRawData2']), time.monotonic_ns())
      except Exception:  # an optional display input must never stop modeld
        DH.lane_marking = None
    if hasattr(model, 'update'):
      model.update(sm, meta_main)
    desire = DH.desire
    is_rhd = sm["driverMonitoringState"].isRHD
    frame_id = sm["roadCameraState"].frameId
    v_ego = max(sm["carState"].vEgo, 0.)
    #lat_delay = sm["liveDelay"].lateralDelay + LAT_SMOOTH_SECONDS
    if sm.updated["liveCalibration"] and sm.seen['roadCameraState'] and sm.seen['deviceState']:
      device_from_calib_euler = np.array(sm["liveCalibration"].rpyCalib, dtype=np.float32)

      calib_done = sm["liveCalibration"].calStatus == log.LiveCalibrationData.Status.calibrated
      applied_yaw_trim_deg = camera_yaw_trim_deg if calib_done else 0.0

      if applied_yaw_trim_deg != 0.0:
        device_from_calib_euler[2] -= np.radians(applied_yaw_trim_deg)

      dc = DEVICE_CAMERAS[(str(sm['deviceState'].deviceType), str(sm['roadCameraState'].sensor))]
      model_transform_main = get_warp_matrix(device_from_calib_euler, dc.ecam.intrinsics if main_wide_camera else dc.fcam.intrinsics, False).astype(np.float32)
      has_wide_camera = use_extra_client or main_wide_camera
      model_transform_extra = get_warp_matrix(device_from_calib_euler, dc.ecam.intrinsics if has_wide_camera else dc.fcam.intrinsics, True).astype(np.float32)
      live_calib_seen = True

    traffic_convention = np.zeros(2)
    traffic_convention[int(is_rhd)] = 1

    vec_desire = np.zeros(ModelConstants.DESIRE_LEN, dtype=np.float32)
    if desire >= 0 and desire < ModelConstants.DESIRE_LEN:
      vec_desire[desire] = 1

    # tracked dropped frames
    vipc_dropped_frames = max(0, meta_main.frame_id - last_vipc_frame_id - 1)
    frames_dropped = frame_dropped_filter.update(min(vipc_dropped_frames, 10))
    if run_count < 10: # let frame drops warm up
      frame_dropped_filter.x = 0.
      frames_dropped = 0.
    run_count = run_count + 1

    frame_drop_ratio = frames_dropped / (1 + frames_dropped)
    prepare_only = vipc_dropped_frames > 0
    if prepare_only:
      cloudlog.error(f"camera dropped {vipc_dropped_frames} frames; advancing model history")

    bufs = {name: buf_extra if 'big' in name else buf_main for name in model.vision_input_names}
    transforms = {name: model_transform_extra if 'big' in name else model_transform_main for name in model.vision_input_names}
    frame_delay = DT_MDL # compensate for time passed since the frame was captured: current_time - timestamp_eof is 50ms on average
    action_delay = DT_MDL / 2 # middle of the interval between model output (current state) and next frame (expected state)
    lat_action_t = lat_delay_dynamic + frame_delay + action_delay
    long_action_t = long_delay + frame_delay + action_delay
    inputs: dict[str, np.ndarray] = {
      'desire_pulse': vec_desire,
      'traffic_convention': traffic_convention,
      'action_t': np.array([lat_action_t, long_action_t], dtype=np.float32),
    }

    inputs.update(nav_input.update(model, sm, v_ego))

    inference_started = time.monotonic()
    if parallax_enabled:
      px_mode = params.get_int('CarrotCruiseMode')
      px_calibrated = use_extra_client and calib_done and not prepare_only
      if hasattr(model, 'parallax_input'):
        model.noo_motion = None
        if parallax.valid_input(1, sm, meta_main, meta_extra, px_calibrated, inference_started):
          model.noo_motion = (meta_main.frame_id, meta_main.timestamp_eof, parallax.motion_speed(sm['carState']),
                              sm['controlsState'].curvature)
        sample = parallax.request(px_mode, sm, meta_main, meta_extra, px_calibrated, inference_started)
        audio = px_sensors.read_audio(active=sample is not None, defer=getattr(model, 'active', False))
        model.parallax_input = None
        if sample is not None:
          model.parallax_input = partial(px_sensors.prepare, sample, buf_extra, dc.ecam.intrinsics, device_from_calib_euler, audio)
    prepared_messages = []
    early_settings = []
    settings_ms = 0.
    setup_model = model if parallax_enabled and hasattr(model, 'frame_setup') else None
    if setup_model is not None:
      def setup_output():
        model_event = messaging.new_message('modelV2')
        prepare_model_layout(model_event.modelV2)
        prepared_messages.extend((model_event, messaging.new_message('drivingModelData'), messaging.new_message('cameraOdometry')))
        if DH.kick_supported:
          # One sample for this in-flight frame only. Never let an optional read abort USB.
          t0 = time.monotonic()
          try:
            early_settings.append((DH.read_indicator_settings(), (time.monotonic() - t0) * 1000))
          except Exception:
            pass  # Repeat the original read in DH.update.
      model.frame_setup = setup_output
    mt1 = time.perf_counter()
    camera_age_at_run_ms = (inference_started - meta_main.timestamp_eof * 1e-9) * 1000
    inference_cpu_start = time.thread_time()
    try:
      model_output = model.run(bufs, transforms, inputs, prepare_only)
    except Exception as exc:
      if not params.get_bool("UsbGpuActive") or small_model is None:
        raise
      cloudlog.exception("eGPU model failed, falling back to internal GPU")
      queue_usbgpu_error_tmux(params, "runtime model execution failed")
      params.put_bool("UsbGpuActive", False)
      params.put_bool("UsbGpuStartupFailed", True)
      params.put_bool("UsbGpuLoading", False)
      usbgpu_startup_pending = False
      model = small_model
      if internal_needs_reset:
        model.reset()
        internal_needs_reset = False
      if egpu_recovery is not None:
        try:
          egpu_recovery.failed(exc)
        except Exception:
          cloudlog.exception('eGPU recovery could not be armed')
          egpu_recovery = None
      else:
        log_event('retry_stopped', reason='background recovery unavailable', retry=False, active_model='internal')
      run_count = 0
      # The failed USB wait can outlive this camera buffer by a second. Receive
      # a fresh synchronized pair before running/publishing the internal model.
      # Account for the consumed failed frame; the next frame still performs
      # the ordinary dropped-frame catch-up when required.
      last_vipc_frame_id = meta_main.frame_id
      continue
    finally:
      if setup_model is not None:
        setup_model.frame_setup = None
    mt2 = time.perf_counter()
    post.reset()
    inference_cpu_ms = (time.thread_time() - inference_cpu_start) * 1000
    model_execution_time = mt2 - mt1
    inference_backend, inference_usbgpu = type(model).__name__, model.usbgpu

    if model_output is not None:
      shadow_payload = model_output.pop('_signal_shadow', None)
      if shadow_payload is not None:
        shadow_client, shadow_sample = shadow_payload
        shadow_client.submit(shadow_sample, meta_main.frame_id, meta_extra.frame_id, meta_main.timestamp_eof)
      post.mark("shadow")
      layout_ready = bool(prepared_messages) and getattr(model, 'active', False)
      if layout_ready:
        modelv2_send, drivingdata_send, posenet_send = prepared_messages
        for event in prepared_messages:
          event.logMonoTime = int(time.monotonic() * 1e9)
      else:
        modelv2_send = messaging.new_message('modelV2')
        drivingdata_send = messaging.new_message('drivingModelData')
        posenet_send = messaging.new_message('cameraOdometry')

      indicator_settings = None
      if layout_ready and early_settings:
        indicator_settings, settings_ms = early_settings[-1]
      post.mark("layout")
      lat_smooth_seconds_dynamic, y_std_1s, lat_smooth_extra = get_lat_smooth_seconds_dynamic(
          model_output,
          lat_smooth_seconds,
        )
      if custom_lat_delay > 0.0:
        lat_delay_dynamic = custom_lat_delay + lat_smooth_seconds_dynamic
      else:
        lat_delay_dynamic = sm["liveDelay"].lateralDelay + lat_smooth_seconds_dynamic

      action = get_action_from_model(model_output, prev_action, lat_action_t, long_action_t, v_ego, lat_smooth_seconds_dynamic, vEgoStopping)
      post.mark("action")
      if parallax_enabled:
        parallax.publish(model_output, action, px_mode, sm, meta_main, meta_extra, px_calibrated, inference_started)
        observation = model_output.pop('_ready_forecast', None)
        corrections = model_output.pop('_noo', None)
        if observation is not None and corrections is not None:
          publish_forecast(modelv2_send.modelV2, observation, sm, meta_main, meta_extra, px_calibrated,
                           px_mode, inference_started)
        if corrections is not None:
          apply_readout(action, corrections, modelv2_send.modelV2.nooReadout)
        now = time.monotonic()
        lane_assist.apply(action, model_output, sm, meta_main.frame_id,
                          DH.lane_change_state != log.LaneChangeState.off, now, enabled=lane_switch.update(now))
        if action.parallaxMode:
          scene = model_output.pop('_parallax_scene', None)
          modelv2_send.modelV2.parallaxHead = 'V4.4.6'
          if scene is not None:
            from openpilot.selfdrive.modeld.parallax.scene import publish_scene
            publish_scene(modelv2_send.modelV2, scene)
        else:
          model_output.pop('_parallax_scene', None)
      post.mark("parallax")
      prev_action = action
      fill_model_msg(modelv2_send, model_output, action,
                     publish_state, meta_main.frame_id, meta_extra.frame_id, frame_id,
                     frame_drop_ratio, meta_main.timestamp_eof, model_execution_time, live_calib_seen, layout_ready=layout_ready)

      post.mark("model_fill")
      desire_state = modelv2_send.modelV2.meta.desireState
      l_lane_change_prob = desire_state[log.Desire.laneChangeLeft]
      r_lane_change_prob = desire_state[log.Desire.laneChangeRight]
      lane_change_prob = l_lane_change_prob + r_lane_change_prob
      indicator_now = time.monotonic()
      indicator_valid = modelv2_send.valid and all(
        sm.valid[k] and sm.alive[k] and 0 <= indicator_now-sm.recv_time[k] < .35
        for k in ('carState', 'carControl'))
      turn_hold_allowed, turn_pose = False, None
      pose = sm['livePose']
      indicator_yaw_rate = (pose.angularVelocityDevice.z if sm.valid['livePose'] and sm.alive['livePose'] and
                            0 <= indicator_now-sm.recv_time['livePose'] < .2 and pose.inputsOK and pose.sensorsOK and
                            0 <= time.clock_gettime_ns(getattr(time, "CLOCK_BOOTTIME", time.CLOCK_MONOTONIC)) -
                            sm.logMonoTime['livePose'] < 200_000_000 and
                            pose.posenetOK and pose.angularVelocityDevice.valid else None)
      if DH.tesla_auto_signals:
        turn_hold_allowed, turn_pose = turn_signal_context(sm, sm['carState'], indicator_now,
          time.clock_gettime_ns(getattr(time, "CLOCK_BOOTTIME", time.CLOCK_MONOTONIC)),
          not sm['carControl'].latActive and params.get_bool("AlwaysLateral"))
        turn_hold_allowed &= indicator_valid
      turn_navigation = None
      if (modelv2_send.modelV2.nooReadout.present and sm.valid['navRoute'] and len(sm['navRoute'].coordinates) >= 2 and
          0 <= indicator_now - sm.recv_time['navRoute'] < 3 and sm.valid['navInstructionCarrot'] and
          0 <= indicator_now - sm.recv_time['navInstructionCarrot'] < .35):
        turn_navigation = (sm['navRoute'].carrotRouteId, sm['navInstructionCarrot'].allManeuvers)
      post.mark("indicator_context")
      DH.update(sm['carState'], modelv2_send.modelV2, sm['carControl'].latActive, lane_change_prob, sm['carrotMan'], sm['radarState'],
                carstate_updated=sm.updated['carState'], indicator_valid=indicator_valid, indicator_curvature=sm['carControl'].actuators.curvature,
                indicator_yaw_rate=indicator_yaw_rate, turn_navigation=turn_navigation, turn_map_valid='nav_map' in inputs,
                assistant_valid=indicator_valid and sm.valid['radarState'] and sm.alive['radarState'] and
                0 <= indicator_now-sm.recv_time['radarState'] < .35,
                atc_valid=indicator_valid and all(sm.valid[k] and sm.alive[k] and
                  0 <= indicator_now-sm.recv_time[k] < .35 for k in ('carrotMan', 'radarState')),
                turn_hold_allowed=turn_hold_allowed, turn_pose=turn_pose,
                indicator_settings=indicator_settings, post_timing=post)
      post.mark("desire")
      modelv2_send.modelV2.meta.laneChangeState = DH.lane_change_state
      modelv2_send.modelV2.meta.laneChangeDirection = DH.lane_change_direction
      modelv2_send.modelV2.meta.atcLaneChange = DH.atc_lane_change
      modelv2_send.modelV2.meta.desireLog = DH.desireLog #carrot
      modelv2_send.modelV2.meta.laneChangeBlinkerHold = DH.blinker_hold_direction
      modelv2_send.modelV2.meta.leverTurn = DH.lever_turn
      modelv2_send.modelV2.meta.laneChangeDouble = DH.lane_change_double
      modelv2_send.modelV2.meta.autoTurnSignal = DH.auto_turn_signal
      modelv2_send.modelV2.meta.autoTurnSignalLaneChange = DH.auto_turn_signal_lane_change
      modelv2_send.modelV2.meta.assistantLaneSignalId = DH.assistant_lane.signal_id
      modelv2_send.modelV2.meta.assistantLaneSignalRoute = DH.assistant_lane.signal_route
      modelv2_send.modelV2.meta.autoTurnSignalDirection = DH.auto_signal_direction
      modelv2_send.modelV2.meta.autoTurnSignalRequestId = DH.auto_signal_request_id
      modelv2_send.modelV2.meta.manualLaneIndicator = DH.boundary_indicator.request_direction
      modelv2_send.modelV2.meta.manualLaneIndicatorMonoTime = int(DH.boundary_indicator.request_time * 1e9)
      observation = DH.model_indicator.active
      modelv2_send.modelV2.meta.observedIndicator = observation.direction if observation else 0
      modelv2_send.modelV2.meta.observedIndicatorMonoTime = int(DH.model_indicator.request_time * 1e9)
      modelv2_send.modelV2.meta.observedIndicatorSource = DH.model_indicator.reason
      modelv2_send.modelV2.meta.indicatorIsolationMask = DH.boundary_indicator.blocked
      modelv2_send.modelV2.meta.indicatorJournalMonoTime = int(DH.indicator_journal_time * 1e9)
      preparation = DH.model_indicator.candidate
      if preparation and not (DH.model_path_indicator_enabled if preparation[1] == 'model_path' else DH.model_desire_indicator_enabled):
        preparation = None
      if DH.boundary_indicator_enabled and DH.boundary_indicator.episode:
        preparation = (DH.boundary_indicator.episode['direction'], 'manual')
      if DH.manual_turn_indicator_enabled and DH.model_indicator.manual_turn.candidate:
        preparation = DH.model_indicator.manual_turn.candidate
      modelv2_send.modelV2.meta.indicatorPrepareDirection = preparation[0] if preparation and not observation else 0
      modelv2_send.modelV2.meta.indicatorPrepareSource = preparation[1] if preparation and not observation else ''
      post.mark("indicator_output")
      if boundary_observer is not None:
        # Read-only experiment: independent of navigation freshness, no request/desire assignment.
        boundary_observer.observe(indicator_now, sm['carState'], modelv2_send.modelV2,
          enabled=DH.boundary_indicator_enabled,
          valid=modelv2_send.valid and sm.valid['carState'] and sm.alive['carState'] and
                0 <= indicator_now-sm.recv_time['carState'] < .35,
          busy=DH.lane_change_state in (log.LaneChangeState.laneChangeStarting, log.LaneChangeState.laneChangeFinishing),
          legacy_direction=DH.boundary_indicator.request_direction)

      post.mark("boundary")
      drivingdata_send.drivingModelData.meta.laneChangeState = DH.lane_change_state
      drivingdata_send.drivingModelData.meta.laneChangeDirection = DH.lane_change_direction

      modelv2_send.modelV2.meta.laneWidthLeft = float(DH.left.lane_width)
      modelv2_send.modelV2.meta.laneWidthRight = float(DH.right.lane_width)
      modelv2_send.modelV2.meta.distanceToRoadEdgeLeft = float(DH.left.dist_to_edge)
      modelv2_send.modelV2.meta.distanceToRoadEdgeRight = float(DH.right.dist_to_edge)
      modelv2_send.modelV2.meta.desire = DH.desire
      modelv2_send.modelV2.meta.laneChangeProb = DH.lane_change_ll_prob
      # Retain the wire field for older log/replay readers; this limiter is retired.
      modelv2_send.modelV2.meta.modelTurnSpeed = 200.0
      modelv2_send.modelV2.meta.laneChangeAvailableLeft = DH.lane_change_available_left
      modelv2_send.modelV2.meta.laneChangeAvailableRight = DH.lane_change_available_right
      radar_fresh = sm.alive['radarState'] and sm.valid['radarState'] and 0 <= time.monotonic() - sm.recv_time['radarState'] < .35
      modelv2_send.modelV2.meta.cornerBlockedLeft = radar_fresh and DH.left.corner_blocked
      modelv2_send.modelV2.meta.cornerBlockedRight = radar_fresh and DH.right.corner_blocked
      mt3 = time.perf_counter()
      drivingdata_send.drivingModelData.modelExecutionTime = mt3 - mt1

      post.mark("meta")
      fill_driving_model_data(drivingdata_send, modelv2_send,
                              position=model_output['plan'][0, :, Plan.POSITION] if layout_ready else None)
      # Slow PC inference can exceed locationd's rewind window. The simulator
      # pose represents current simulated motion, so timestamp it at publish.
      pose_timestamp_eof = time.monotonic_ns() if SIMULATION else meta_main.timestamp_eof
      post.mark("driving_fill")
      fill_pose_msg(posenet_send, model_output, meta_main.frame_id, vipc_dropped_frames, pose_timestamp_eof, live_calib_seen)
      post.mark("pose_fill")
      pm.send('modelV2', modelv2_send)
      post.mark("model_send")
      pm.send('drivingModelData', drivingdata_send)
      post.mark("driving_send")
      pm.send('cameraOdometry', posenet_send)
      post.mark("pose_send")
      if usbgpu_startup_pending:
        # Clear only after all first-frame outputs are on the bus so selfdrived
        # cannot observe "ready" before modelV2 and its dependants can run.
        params.put_bool("UsbGpuLoading", False)
        usbgpu_startup_pending = False
        cloudlog.warning("eGPU first model output published; startup complete")
        log_event('live_output_resumed', frame_id=meta_main.frame_id, active_model='eGPU')
    last_vipc_frame_id = meta_main.frame_id
    if egpu_recovery is not None and model is small_model:
      try:
        # Observe actual publication and full post-camera work, not just a
        # successful GPU call. Recovery never supplies a substitute prediction.
        now = time.monotonic()
        healthy_output = (model_output is not None and modelv2_send.valid and
                          0 <= now - meta_main.timestamp_eof * 1e-9 < .15)
        egpu_recovery.observe(healthy_output, now - camera_ready, vipc_dropped_frames)
        recovered = egpu_recovery.tick(sm, params.get_bool('UsbGpuPresent'))
        if recovered is not None:
          model = recovered
          internal_needs_reset = True
          params.put_bool('UsbGpuStartupFailed', False)
          params.put_bool('UsbGpuActive', True)
          params.put_bool('UsbGpuLoading', True)
          usbgpu_startup_pending = True
          run_count = 0
          cloudlog.warning('eGPU recovered; selected at the Jetlink transition gate')
      except Exception:
        cloudlog.exception('eGPU recovery disabled; retaining internal model')
        if egpu_recovery.task is not None:
          egpu_recovery.task.cancel.set()
        egpu_recovery = None
    post.mark("recovery")
    post_ms = (time.perf_counter() - mt2) * 1000
    # Keep all phases for the slowest single frame, not maxima taken from different frames.
    slow = {k: round(v, 3) for k, v in post.metrics.items()} if post_ms >= 6 else {}
    camera_gap.record(meta_main.frame_id, vipc_dropped_frames, inference_backend,
                      camera_wait=(camera_ready - loop_start) * 1000,
                      pre_receive=pre_receive_ms, camera_recv=camera_recv_ms, pre_cpu=pre_cpu_ms, recv_cpu=recv_cpu_ms,
                      loop_count=frame, refresh=int(frame % 100 == 0), poll_id=polls, poll_errors=poll_errors,
                      worker_usb=usb_ms, worker_manifest=manifest_ms, worker_total=poll_ms,
                      before_inference=(inference_started - camera_ready) * 1000,
                      inference=model_execution_time * 1000,
                      postprocess=post_ms, settings_overlap=settings_ms, **slow,
                      loop=(time.monotonic() - loop_start) * 1000)
    diagnostics.record(
      context={'backend': inference_backend, 'usbgpu': inference_usbgpu, 'frame_id': meta_main.frame_id,
               'post_phases_ms': slow},
      camera_wait_ms=(camera_ready - loop_start) * 1000,
      pre_receive_ms=pre_receive_ms, camera_recv_ms=camera_recv_ms, pre_cpu_ms=pre_cpu_ms, recv_cpu_ms=recv_cpu_ms,
      poll_count=polls, poll_cost_ms=poll_ms, poll_errors=poll_errors,
      camera_age_at_run_ms=camera_age_at_run_ms,
      inference_ms=model_execution_time * 1000, inference_thread_cpu_ms=inference_cpu_ms,
      postprocess_ms=post_ms, settings_overlap_ms=settings_ms,
      loop_ms=(time.monotonic() - loop_start) * 1000, thread_cpu_ms=(time.thread_time() - cpu_start) * 1000,
      dropped_frames=vipc_dropped_frames, published=int(model_output is not None),
      **(getattr(getattr(model, 'warp', None), 'stage_timings', {}) if getattr(model, 'active', False) else {}),
    )


if __name__ == "__main__":
  try:
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument('--demo', action='store_true', help='A boolean for demo mode.')
    args = parser.parse_args()
    main(demo=args.demo)
  except KeyboardInterrupt:
    cloudlog.warning("got SIGINT")
