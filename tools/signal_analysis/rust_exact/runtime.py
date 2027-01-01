"""Single onroad tracker and bounded red-light wait cadence."""
import hashlib
from pathlib import Path
import platform
import sys

ARM_SHA256 = 'ce6bf16b0f8924ba0a5de440c7d627f8f5655a535b77874cbbfb4f785040c466'
LIBRARY = Path(__file__).parent / 'prebuilt/aarch64/libsignal_tracker.so'
OPTIONS = dict(daytime_cores=True, robust_tracking=True, verified_lamps=True)


def stopped_in_drive(car, valid, age_ns):
  """Gate the stopped features on a fresh carState at image receipt."""
  return bool(valid and 0 <= age_ns <= 130_000_000 and car.canValid and not car.canTimeout
              and car.gearShifter == 'drive' and car.standstill and abs(car.vEgo) < .1 and not car.gasPressed)


class WaitCadence:
  """Change only inter-frame sleep. Enter on fresh confirmed red during a valid D stop."""
  def __init__(self):
    self.last = self.red = None

  def update(self, eof, stopped, result):
    if self.last is None or not 0 < eof-self.last <= 250_000_000:
      self.red = None
    self.last = eof
    if not stopped or result['state'] == 'green':
      self.red = None
    elif result['state'] == 'red' and any(t['age'] == 0 and t['state'] == 'red' and t['support_state'] == 'red'
                                         and t['seen_red'] for t in result['tracks']):
      self.red = eof
    # Keep the faster cadence through the brief unlit interval, never carry a color.
    return self.red is not None and eof-self.red <= 600_000_000

  @staticmethod
  def period_ns(cpu_ns, waiting):
    # No catch-up. At most one new image per 50 ms. Budget 70% while waiting, 50% elsewhere.
    return max(50_000_000, (10*cpu_ns+6)//7 if waiting else 2*cpu_ns)


def open_native():
  if sys.platform != 'linux' or platform.machine() != 'aarch64':
    return None
  if hashlib.sha256(LIBRARY.read_bytes()).hexdigest() != ARM_SHA256:
    raise ValueError('signal tracker digest mismatch')
  from .adapter import RustTracker
  return RustTracker(LIBRARY, **OPTIONS, recover_red=True, faster_green=True, dim_green=True)


def control_record(record):
  # Supplemental visual confirmations must not become control evidence.
  if not any('confirmation' in t for t in record['tracks']):
    return record
  tracks = []
  for t in record['tracks']:
    if 'confirmation' in t:
      t = dict(t)
      t['state'] = t.pop('base_state', 'unknown')
      del t['confirmation']
    tracks.append(t)
  return dict(record, tracks=tracks)


class Observer:
  """Own native resources across camera sessions. Fall back once per worker."""
  def __init__(self, log):
    self.log = log
    self.failed = False
    self.tracker = None
    self.cadence = WaitCadence()

  def reset(self, reference):
    self.close()
    self.cadence = WaitCadence()
    if reference and not self.failed:
      try:
        self.tracker = open_native()
      except Exception:
        self.disable()

  def disable(self):
    self.failed = True
    self.close()
    self.log.exception('signalRustTrackerFallback')

  def close(self):
    if self.tracker is not None:
      self.tracker.close()
      self.tracker = None
