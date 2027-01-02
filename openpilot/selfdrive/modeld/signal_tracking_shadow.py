"""Road-camera observer; SignalAssistMode selects display/veto and preparation."""
import hashlib
import json
import os
from pathlib import Path
import time

from openpilot.selfdrive.carrot.signal_camera import C3_SIZE, C3_VIEW, REFERENCE_SIZE
from openpilot.selfdrive.modeld.signal_color_shadow import DIRECTORY, configure_worker_scheduling, requested

MAX_INPUT_AGE_MS = 150
MAX_RESULT_AGE_MS = 200


def tracking_requested(directory=DIRECTORY):
  from openpilot.selfdrive.carrot.signal_mode import flag_override
  override = flag_override(Path(directory) / 'tracking_enabled')
  if override is not None:
    return override
  try:
    return (Path(directory) / 'tracking_enabled').read_text().strip() == '1'
  except OSError:
    return False


def comparison_requested(directory=DIRECTORY):
  try:
    return (Path(directory) / 'daytime_comparison_enabled').read_text().strip() == '1'
  except OSError:
    return False


def revalidated_requested(directory=DIRECTORY):
  try:
    return (Path(directory) / 'revalidated_enabled').read_text().strip() == '1'
  except OSError:
    return False


def new_trackers(factory, comparison, revalidated=False, *, single=False):
  if single:
    return factory(daytime_cores=True, robust_tracking=True, verified_lamps=True), None
  legacy = factory(daytime_cores=True, robust_tracking=True) if revalidated and not comparison else factory()
  daytime = (factory(daytime_cores=True, robust_tracking=True) if revalidated else factory(daytime_cores=True)) if comparison else None
  return legacy, daytime


def publish_control_observation(result, frame_id, timestamp, session, *, comparison, publisher):
  # Comparison sessions never publish either engine to the control transport,
  # even if assist_enabled is accidentally re-enabled separately.
  if not comparison:
    publisher(result, frame_id, timestamp, session)


def next_delay(wall, cpu, waiting=False):
  # At most 20 Hz. Only confirmed D-stop signal waits may use 70% of a core.
  # Preemption / I/O already leaves the CPU idle. Count that time instead of
  # sleeping for a second full CPU duration after the thread resumes.
  if waiting:
    from tools.signal_analysis.rust_exact.runtime import WaitCadence  # noqa: TID251
    return max(0., WaitCadence.period_ns(round(cpu * 1e9), True) / 1e9 - wall)
  return max(0., .05 - wall, 2 * cpu - wall)


def copy_nv12_rgb(frame):
  import cv2
  import numpy as np
  width, height, stride, offset = int(frame.width), int(frame.height), int(frame.stride), int(frame.uv_offset)
  if (width, height) not in (REFERENCE_SIZE, C3_SIZE) or stride < width or stride % 2 or offset < stride * height:
    raise ValueError('unsupported tracking camera geometry')
  raw = np.frombuffer(frame.data, np.uint8)
  end = offset + stride * (height // 2)
  if raw.size < end:
    raise ValueError('truncated tracking camera buffer')
  # OpenCV accepts padded planes directly. The returned RGB owns its storage;
  # retain the caller's post-conversion frame-ID check against IPC buffer reuse.
  y = np.ndarray((height, width), np.uint8, buffer=raw, strides=(stride, 1))
  uv = np.ndarray((height // 2, width // 2, 2), np.uint8, buffer=raw,
                  offset=offset, strides=(stride, 2, 1))
  if (width, height) == C3_SIZE:
    # Reduce NV12 planes before RGB expansion, preserving the full road view.
    w, h = C3_VIEW
    y = cv2.resize(y, (w, h), interpolation=cv2.INTER_AREA)
    uv = cv2.resize(uv, (w//2, h//2), interpolation=cv2.INTER_AREA)
  return cv2.cvtColorTwoPlane(y, uv, cv2.COLOR_YUV2RGB_NV12)


def result_fields(result, age_ms):
  fresh = 0 <= age_ms <= MAX_RESULT_AGE_MS
  return {'prediction': result['state'] if fresh else 'unknown', 'fresh': fresh,
          'reason': result['reason'] if fresh else 'stale_result', 'control_permission': False}


def parked_inactive(sm, now):
  # A stop in D (including a red light) must keep full observation history.
  for topic, age in (('carState', .10), ('selfdriveState', .25)):
    if not (sm.seen[topic] and sm.valid[topic] and 0 <= now - sm.logMonoTime[topic] / 1e9 <= age):
      return False
  car, drive = sm['carState'], sm['selfdriveState']
  return (car.canValid and not car.canTimeout and car.gearShifter == 'park' and car.standstill
          and abs(car.vEgo) < .1 and not car.brakePressed and not car.gasPressed
          and not drive.enabled and not drive.active)


class ParkPause:
  """Check every road frame, including during rest. Never wait for a timer to wake."""
  def __init__(self, sm):
    self.sm = sm
    self.since = None

  def update(self):
    self.sm.update(0)
    now = time.monotonic()
    if not parked_inactive(self.sm, now):
      self.since = None
      return False
    if self.since is None:
      self.since = now
    return now - self.since >= 1.


def park_pause():
  from openpilot.cereal import messaging
  return ParkPause(messaging.SubMaster(['carState', 'selfdriveState']))


def run(directory=DIRECTORY, duration=None, comparison_override=None):
  import fcntl
  directory = Path(directory)
  if not requested(directory) or not tracking_requested(directory):
    return
  directory.mkdir(parents=True, exist_ok=True)
  from contextlib import ExitStack
  with (directory / 'worker.lock').open('w') as lock, ExitStack() as cleanup:
    try:
      fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
      return
    configure_worker_scheduling()
    for name in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS'):
      os.environ[name] = '1'
    import cv2
    from tools.signal_analysis import signal_tracker  # noqa: TID251 - repository-root experiment, not openpilot/tools
    from msgq.visionipc import VisionIpcClient, VisionStreamType
    from openpilot.common.swaglog import cloudlog
    cv2.setNumThreads(1)
    cv2.ocl.setUseOpenCL(False)
    configure_worker_scheduling()
    source_sha = hashlib.sha256(Path(signal_tracker.__file__).read_bytes()).hexdigest()
    from openpilot.selfdrive.carrot.signal_assist_runtime import publish_observation, requested as flag_requested
    from openpilot.selfdrive.carrot.signal_display import display_requested, publish_display
    from openpilot.selfdrive.carrot.signal_start_guard import publish_start_observation
    from openpilot.selfdrive.carrot.signal_stop_prepare_runtime import publish_prepare_observation
    from openpilot.selfdrive.carrot.lead_brake_lights import BrakeRuntime
    brake_observer = BrakeRuntime()
    comparison_selection = comparison_requested(directory)
    comparison = comparison_selection if comparison_override is None else comparison_override
    revalidated = revalidated_requested(directory)
    single = directory == DIRECTORY
    if single:
      # Production consumes one selected tracker. Legacy A/B remains available
      # only in a separate experiment directory, never as extra onroad work.
      comparison, revalidated = True, True
    from tools.signal_analysis.rust_exact.runtime import ARM_SHA256, Observer, control_record, stopped_in_drive  # noqa: TID251
    observer = Observer(cloudlog)
    previous_size = REFERENCE_SIZE

    def new_tracker():
      observer.reset(single and previous_size == REFERENCE_SIZE)
      if observer.tracker is not None:
        return observer.tracker, None, f'{os.getpid()}:{time.monotonic_ns()}'
      return (*new_trackers(signal_tracker.SignalTracker, comparison, revalidated, single=single), f'{os.getpid()}:{time.monotonic_ns()}')
    tracker, daytime_tracker, session_id = new_tracker()
    client = VisionIpcClient('camerad', VisionStreamType.VISION_STREAM_ROAD, True)
    start = time.monotonic()
    cloudlog.event('signalTrackingShadowLoaded', mode='tracking_observation',
                   algorithm_sha256=ARM_SHA256 if observer.tracker is not None else source_sha,
                   runtime=cv2.__version__, pid=os.getpid(), max_hz=20, target_cpu_duty=.5,
                   rust_available=observer.tracker is not None, wait_cpu_duty=.7 if observer.tracker is not None else .5,
                   stream='road', supported_sizes=[REFERENCE_SIZE, C3_SIZE], control_permission=False,
                   assist_transport=not comparison, daytime_comparison=comparison, revalidated=revalidated,
                   single_tracker=single, verified_lamps=single)
    park = None
    if single:
      try:
        park = park_pause()
      except Exception:
        cloudlog.event('signalParkPauseUnavailable')
    review = None
    review_failed = False
    paused = False
    previous_id = None
    last_file = 0.
    while (requested(directory) and tracking_requested(directory) and comparison_requested(directory) == comparison_selection
           and (single or revalidated_requested(directory) == revalidated)
           and (duration is None or time.monotonic() - start < duration)):
      if not client.is_connected() and not client.connect(False):
        tracker, daytime_tracker, session_id = new_tracker()
        time.sleep(.2)
        continue
      frame = client.recv(timeout_ms=100)
      if frame is None:
        tracker, daytime_tracker, session_id = new_tracker()
        continue
      frame_id, eof = int(client.frame_id), int(client.timestamp_eof)
      size = (int(frame.width), int(frame.height))
      if previous_size != size:
        previous_size = size
        tracker, daytime_tracker, session_id = new_tracker()
        previous_id = None
      if frame_id == previous_id:
        time.sleep(.005)
        continue
      gap = None if previous_id is None else frame_id - previous_id
      if gap is not None and gap <= 0:
        tracker, daytime_tracker, session_id = new_tracker()
      previous_id = frame_id
      work_start, cpu_start = time.monotonic(), time.process_time()
      input_age = (time.monotonic_ns() - eof) / 1e6
      if not 0 <= input_age <= MAX_INPUT_AGE_MS:
        tracker, daytime_tracker, session_id = new_tracker()
        cloudlog.event('signalTrackingShadowSkipped', frame_id=frame_id, timestamp_eof=eof,
                       reason='stale_input', input_age_ms=input_age)
        time.sleep(.05)
        continue
      stopped = False
      try:
        resting = park is not None and park.update()
        if observer.tracker is not None and park is not None:
          sm = park.sm
          stopped = stopped_in_drive(sm['carState'], sm.seen['carState'] and sm.valid['carState'],
                                     time.monotonic_ns() - sm.logMonoTime['carState'])
      except Exception:
        # Lose only the optional idle optimization on a messaging failure.
        park, resting = None, False
        cloudlog.event('signalParkPauseUnavailable')
      if resting:
        if not paused:
          # End this tracking session explicitly. A quick shift out of P must
          # never see pre-pause color, template or brake-lamp history.
          tracker, daytime_tracker, session_id = new_tracker()
          empty = dict(tracks=[], session=session_id, frame_id=frame_id, timestamp_eof=eof, source_size=size)
          try:
            if size == REFERENCE_SIZE:
              publish_start_observation(empty, directory)
              publish_prepare_observation(empty, directory)
            if display_requested(directory / 'display_enabled'):
              publish_display(empty)
          except (OSError, ValueError):
            cloudlog.exception('signalParkClearFailed')
          cloudlog.event('signalParkPaused', frame_id=frame_id)
          paused = True
        continue
      if paused:
        gap = None
        last_file = 0.
        paused = False
        cloudlog.event('signalParkResumed', frame_id=frame_id)
      rgb = copy_nv12_rgb(frame)
      if int(frame.frame_id) != frame_id:
        tracker, daytime_tracker, session_id = new_tracker()
        cloudlog.event('signalTrackingShadowSkipped', frame_id=frame_id, timestamp_eof=eof,
                       reason='buffer_reused_during_copy')
        time.sleep(.05)
        continue
      # Only native reference frames have validated control geometry.
      native = size == REFERENCE_SIZE
      view = REFERENCE_SIZE if native else C3_VIEW
      rust = observer.tracker is not None
      if rust:
        try:
          result = tracker.process(rgb, eof / 1e9, stopped=stopped)
        except Exception:
          # Discard this frame and all temporal state. Never replay an old result.
          observer.disable()
          tracker, daytime_tracker, session_id = new_tracker()
          continue
      else:
        result = tracker.process(rgb, eof / 1e9)
      age = (time.monotonic_ns() - eof) / 1e6
      waiting = rust and observer.cadence.update(eof, stopped and 0 <= age <= MAX_RESULT_AGE_MS, result)
      record = {'mode': 'tracking_observation', 'algorithm_sha256': ARM_SHA256 if rust else source_sha, 'stream': 'road',
                'tracker_engine': 'rust' if rust else 'python', 'drive_stopped': stopped, 'signal_wait_boost': waiting,
                'target_cpu_duty': .7 if waiting else .5,
                'frame_id': frame_id, 'frame_gap': gap, 'timestamp_eof': eof,
                'recorded_monotonic_ns': time.monotonic_ns(), 'reference_width': view[0], 'reference_height': view[1],
                'source_size': size, 'input_age_ms': input_age, 'result_age_ms': age,
                'work_ms': (time.monotonic() - work_start) * 1000,
                'cpu_ms': (time.process_time() - cpu_start) * 1000,
                'tracks': result['tracks'], 'daytime_comparison': comparison,
                'start_guard_transport': native and flag_requested(directory / 'start_guard_enabled'),
                'assist_transport': native and not comparison, 'revalidated': revalidated,
                'single_tracker': single, 'verified_lamps': single,
                'session': session_id, **result_fields(result, age)}
      if native:
        try:
          publish_control_observation(result, frame_id, eof / 1e9, session_id,
                                      comparison=comparison, publisher=publish_observation)
        except (OSError, ValueError):
          cloudlog.exception('signalObservationPublishFailed')
      cloudlog.event('signalTrackingShadow', **record)
      comparison_record = None
      if daytime_tracker is not None:
        candidate_start, candidate_cpu = time.monotonic(), time.process_time()
        candidate = daytime_tracker.process(rgb, eof / 1e9)
        candidate_age = (time.monotonic_ns() - eof) / 1e6
        comparison_record = dict(record, mode='daytime_comparison', tracks=candidate['tracks'],
                                 recorded_monotonic_ns=time.monotonic_ns(), result_age_ms=candidate_age,
                                 work_ms=(time.monotonic() - candidate_start) * 1000,
                                 cpu_ms=(time.process_time() - candidate_cpu) * 1000,
                                 pair_work_ms=(time.monotonic() - work_start) * 1000,
                                 baseline_prediction=record['prediction'],
                                 **result_fields(candidate, candidate_age))
        cloudlog.event('signalTrackingDaytimeShadow', **comparison_record)
      selected = comparison_record if comparison_record is not None else record
      if native:
        control = control_record(selected) if rust else selected
        try:
          publish_start_observation(control, directory)
        except (OSError, ValueError, TypeError, KeyError):
          cloudlog.exception('signalStartObservationPublishFailed')
        try:
          publish_prepare_observation(control, directory)
        except (OSError, ValueError, TypeError, KeyError):
          cloudlog.exception('signalPrepareObservationPublishFailed')
      if display_requested(directory / 'display_enabled'):
        try:
          # Independent tmpfs endpoint remains available in comparison mode.
          # It is never consumed as a control observation.
          publish_display(selected)
        except (OSError, ValueError, TypeError, KeyError):
          cloudlog.exception('signalDisplayPublishFailed')
      if time.monotonic() - last_file >= 1:
        temp = directory / 'tracking_latest.tmp'
        temp.write_text(json.dumps(record))
        temp.replace(directory / 'tracking_latest.json')
        if comparison_record is not None:
          temp = directory / 'daytime_comparison_latest.tmp'
          temp.write_text(json.dumps(comparison_record))
          temp.replace(directory / 'daytime_comparison_latest.json')
        last_file = time.monotonic()
      # Independent display/log experiment, after all signal publication. OFF
      # imports no detector and subscribes to no additional messages.
      if native:
        try:
          brake_observer.update(rgb, frame_id, eof / 1e9, session_id, work_start, cloudlog.event)
        except Exception:
          cloudlog.exception('leadBrakeLightsFailed')
      # Only after normal publication. The optional child can acknowledge a free
      # image slot, but cannot send predictions back to the signal tracker.
      if single and native and rust and park is not None and not review_failed:
        try:
          from openpilot.selfdrive.carrot.signal_mode import signal_mode
          if signal_mode() == 2 and sm.valid['carState'] and sm['carState'].gearShifter == 'drive':
            if review is None:
              from tools.signal_analysis.review.transport import Channel  # noqa: TID251
              review = Channel()
              cleanup.callback(review.close)
            if time.monotonic() - work_start < .035:
              review.offer(rgb, control, stopped)
        except Exception:
          review_failed = True
          if review is not None:
            review.close()
          cloudlog.exception('signalReviewUnavailable')
      # A late result is unusable by the consumer's unchanged 200 ms age gate.
      # Do not erase object identity merely because computation ran late: the
      # next camera timestamp still has to pass the tracker's bounded gap and
      # geometric matching. Reconnects, bad input and reordered frames reset it.
      time.sleep(next_delay(time.monotonic() - work_start, time.process_time() - cpu_start, waiting))
    observer.close()
