# must be built with scons
from msgq import fake_event_handle, drain_sock_raw, MultiplePublishersError, IpcError, \
                 Context, Poller, SubSocket, PubSocket, SocketEventHandle, toggle_fake_events, \
                 set_fake_prefix, get_fake_prefix, delete_fake_prefix, wait_for_one_event
import msgq
import os
import capnp
import time

from typing import Optional, List, Union, Dict

from openpilot.cereal import log
from openpilot.cereal.services import SERVICE_LIST
from openpilot.common.utils import MovingAverage

NO_TRAVERSAL_LIMIT = 2**64-1


def pub_sock(endpoint: str) -> PubSocket:
  service = SERVICE_LIST.get(endpoint)
  segment_size = service.queue_size if service else 0
  return msgq.pub_sock(endpoint, segment_size)


def sub_sock(endpoint: str, poller: Optional[Poller] = None, addr: str = "127.0.0.1",
             conflate: bool = False, timeout: Optional[int] = None) -> SubSocket:
  service = SERVICE_LIST.get(endpoint)
  segment_size = service.queue_size if service else 0
  return msgq.sub_sock(endpoint, poller=poller, addr=addr, conflate=conflate,
                       timeout=timeout, segment_size=segment_size)


def reset_context():
  msgq.context = Context()


def log_from_bytes(dat: bytes, struct: capnp.lib.capnp._StructModule = log.Event) -> capnp.lib.capnp._DynamicStructReader:
  with struct.from_bytes(dat, traversal_limit_in_words=NO_TRAVERSAL_LIMIT) as msg:
    return msg


def new_message(service: Optional[str], size: Optional[int] = None, **kwargs) -> capnp.lib.capnp._DynamicStructBuilder:
  args = {
    'valid': False,
    'logMonoTime': int(time.monotonic() * 1e9),
    **kwargs
  }
  dat = log.Event.new_message(**args)
  if service is not None:
    if size is None:
      dat.init(service)
    else:
      dat.init(service, size)
  return dat


def drain_sock(sock: SubSocket, wait_for_one: bool = False) -> List[capnp.lib.capnp._DynamicStructReader]:
  """Receive all message currently available on the queue"""
  msgs = drain_sock_raw(sock, wait_for_one=wait_for_one)
  return [log_from_bytes(m) for m in msgs]


# TODO: print when we drop packets?
def recv_sock(sock: SubSocket, wait: bool = False) -> Optional[capnp.lib.capnp._DynamicStructReader]:
  """Same as drain sock, but only returns latest message. Consider using conflate instead."""
  dat = None

  while 1:
    if wait and dat is None:
      recv = sock.receive()
    else:
      recv = sock.receive(non_blocking=True)

    if recv is None:  # Timeout hit
      break

    dat = recv

  if dat is not None:
    dat = log_from_bytes(dat)

  return dat


def recv_one(sock: SubSocket) -> Optional[capnp.lib.capnp._DynamicStructReader]:
  dat = sock.receive()
  if dat is not None:
    dat = log_from_bytes(dat)
  return dat


def recv_one_or_none(sock: SubSocket) -> Optional[capnp.lib.capnp._DynamicStructReader]:
  dat = sock.receive(non_blocking=True)
  if dat is not None:
    dat = log_from_bytes(dat)
  return dat


def recv_one_retry(sock: SubSocket) -> capnp.lib.capnp._DynamicStructReader:
  """Keep receiving until we get a message"""
  while True:
    dat = sock.receive()
    if dat is not None:
      return log_from_bytes(dat)


class FrequencyTracker:
  def __init__(self, service_freq: float, update_freq: float, is_poll: bool,
               min_update_freq: Optional[float] = None,
               service_freq_range: Optional[tuple[float, float]] = None):
    freq = max(min(service_freq, update_freq), 1.)
    if service_freq_range is not None:
      service_min_freq, service_max_freq = service_freq_range
      if is_poll:
        min_freq = service_min_freq
        max_freq = service_max_freq
      else:
        # A non-polled, conflated socket cannot be observed faster than the
        # SubMaster update loop, but retains the source's slower lower bound.
        min_freq = min(service_min_freq, update_freq)
        max_freq = min(service_max_freq, update_freq)
    elif is_poll:
      min_freq = max_freq = freq
    elif min_update_freq is not None:
      # Multiple poll sockets can wake together or independently. A conflated
      # high-rate service is therefore sampled between the fastest individual
      # poll rate and the sum of all poll rates.
      min_freq = max(min(service_freq, min_update_freq), 1.)
      max_freq = min(freq, update_freq)
    else:
      max_freq = min(freq, update_freq)
      if service_freq >= 2 * update_freq:
        min_freq = update_freq
      elif update_freq >= 2* service_freq:
        min_freq = freq
      else:
        min_freq = min(freq, freq / 2.)

    self.min_freq = min_freq * 0.8
    self.max_freq = max_freq * 1.2
    self.avg_dt = MovingAverage(int(10 * freq))
    self.recent_avg_dt = MovingAverage(int(freq))
    self.prev_time = 0.0

  def record_recv_time(self, cur_time: float) -> None:
    # TODO: Handle case where cur_time is less than prev_time
    if self.prev_time > 1e-5:
      dt = cur_time - self.prev_time

      self.avg_dt.add_value(dt)
      self.recent_avg_dt.add_value(dt)

    self.prev_time = cur_time

  @property
  def valid(self) -> bool:
    if self.avg_dt.count == 0:
      return False

    avg_freq = 1.0 / self.avg_dt.get_average()
    if self.min_freq <= avg_freq <= self.max_freq:
      return True

    avg_freq_recent = 1.0 / self.recent_avg_dt.get_average()
    return self.min_freq <= avg_freq_recent <= self.max_freq


class SubMaster:
  def __init__(self, services: List[str], poll: Optional[Union[str, List[str]]] = None,
               ignore_alive: Optional[List[str]] = None, ignore_avg_freq: Optional[List[str]] = None,
               ignore_valid: Optional[List[str]] = None, addr: str = "127.0.0.1", frequency: Optional[float] = None,
               *, inline_recv: bool = False):
    self.frame = -1
    self.services = services
    self.seen = {s: False for s in services}
    self.updated = {s: False for s in services}
    self.recv_time = {s: 0. for s in services}
    self.recv_frame = {s: 0 for s in services}
    self.sock = {}
    self.data = {}
    self.logMonoTime = {s: 0 for s in services}

    # zero-frequency / on-demand services are always alive and presumed valid; all others must pass checks
    on_demand = {s: SERVICE_LIST[s].frequency <= 1e-5 for s in services}
    self.static_freq_services = set(s for s in services if not on_demand[s])
    self.alive = {s: on_demand[s] for s in services}
    self.freq_ok = {s: on_demand[s] for s in services}
    self._received_freq_ok = dict.fromkeys(services, False)
    self.valid = {s: on_demand[s] for s in services}

    self.freq_tracker: Dict[str, FrequencyTracker] = {}
    self.poller = Poller()
    self.inline_recv = inline_recv and hasattr(self.poller, "recv_ready")
    if poll is None:
      polled_services = set(services)
    elif isinstance(poll, str):
      polled_services = {poll}
    else:
      polled_services = set(poll)
      assert polled_services, "At least one poll service is required"
    assert polled_services <= set(services), "Poll services must be subscribed"
    multiple_poll_services = poll is not None and not isinstance(poll, str) and len(polled_services) > 1
    self.non_polled_services = set(services) - polled_services

    self.ignore_average_freq = [] if ignore_avg_freq is None else ignore_avg_freq
    self.ignore_alive = [] if ignore_alive is None else ignore_alive
    self.ignore_valid = [] if ignore_valid is None else ignore_valid

    self.simulation = bool(int(os.getenv("SIMULATION", "0")))

    # Multiple independently phased poll services can wake the loop at their
    # combined rate. Keep non-polled frequency tracking aligned with that rate.
    assert frequency is None or poll is None, "Do not specify 'frequency' - frequency of the polled service will be used."
    if frequency is not None:
      self.update_freq = frequency
    elif poll is not None and not isinstance(poll, str):
      self.update_freq = sum(SERVICE_LIST[s].frequency for s in polled_services)
    else:
      self.update_freq = max(SERVICE_LIST[s].frequency for s in polled_services)

    for s in services:
      p = self.poller if s not in self.non_polled_services else None
      self.sock[s] = sub_sock(s, poller=p, addr=addr, conflate=True)

      try:
        data = new_message(s)
      except capnp.lib.capnp.KjException:
        data = new_message(s, 0) # lists

      self.data[s] = getattr(data.as_reader(), s)
      self.freq_tracker[s] = FrequencyTracker(
        SERVICE_LIST[s].frequency,
        self.update_freq,
        poll is not None and s in polled_services,
        (max(SERVICE_LIST[p].frequency for p in polled_services)
         if multiple_poll_services and s in self.non_polled_services
         else None),
        SERVICE_LIST[s].frequency_range,
      )

  def __getitem__(self, s: str) -> capnp.lib.capnp._DynamicStructReader:
    return self.data[s]

  def _check_avg_freq(self, s: str) -> bool:
    return SERVICE_LIST[s].frequency > 0.99 and (s not in self.ignore_average_freq) and (s not in self.ignore_alive)

  def update(self, timeout: int = 100) -> None:
    msgs = []
    if self.inline_recv and timeout == 0:
      for dat in self.poller.recv_ready():
        msgs.append(log_from_bytes(dat) if dat is not None else None)
    else:
      for sock in self.poller.poll(timeout):
        msgs.append(recv_one_or_none(sock))

    # non-blocking receive for non-polled sockets
    for s in self.non_polled_services:
      msgs.append(recv_one_or_none(self.sock[s]))
    self.update_msgs(time.monotonic(), msgs)

  def update_msgs(self, cur_time: float, msgs: List[capnp.lib.capnp._DynamicStructReader]) -> None:
    self.frame += 1
    self.updated = dict.fromkeys(self.services, False)
    for msg in msgs:
      if msg is None:
        continue

      s = msg.which()
      self.seen[s] = True
      self.updated[s] = True

      self.freq_tracker[s].record_recv_time(cur_time)
      self.recv_time[s] = cur_time
      self.recv_frame[s] = self.frame
      self.data[s] = getattr(msg, s)
      self.logMonoTime[s] = msg.logMonoTime
      self.valid[s] = msg.valid

    for s in self.static_freq_services:
      # alive if delay is within 10x the expected frequency; checks relaxed in simulator
      self.alive[s] = (cur_time - self.recv_time[s]) < (10. / SERVICE_LIST[s].frequency) or (self.seen[s] and self.simulation)
      # Frequency windows change only on receipt; liveness/age still changes on
      # every loop. Bounds are fixed when these trackers are constructed.
      if self.updated[s]:
        self._received_freq_ok[s] = self.freq_tracker[s].valid
      self.freq_ok[s] = self._received_freq_ok[s] or self.simulation

  def all_alive(self, service_list: Optional[List[str]] = None) -> bool:
    for s in service_list or self.services:
      if s not in self.ignore_alive and not self.alive[s]:
        return False
    return True

  def all_freq_ok(self, service_list: Optional[List[str]] = None) -> bool:
    for s in service_list or self.services:
      if SERVICE_LIST[s].frequency > 0.99 and s not in self.ignore_average_freq and s not in self.ignore_alive and not self.freq_ok[s]:
        return False
    return True

  def all_valid(self, service_list: Optional[List[str]] = None) -> bool:
    for s in service_list or self.services:
      if s not in self.ignore_valid and not self.valid[s]:
        return False
    return True

  def all_checks(self, service_list: Optional[List[str]] = None) -> bool:
    return self.all_alive(service_list) and self.all_freq_ok(service_list) and self.all_valid(service_list)


class PubMaster:
  def __init__(self, services: List[str]):
    self.sock = {}
    for s in services:
      self.sock[s] = pub_sock(s)

  def send(self, s: str, dat: Union[bytes, capnp.lib.capnp._DynamicStructBuilder]) -> None:
    if not isinstance(dat, bytes):
      dat = dat.to_bytes()
    self.sock[s].send(dat)

  def wait_for_readers_to_update(self, s: str, timeout: int, dt: float = 0.05) -> bool:
    for _ in range(int(timeout*(1./dt))):
      if self.sock[s].all_readers_updated():
        return True
      time.sleep(dt)
    return False

  def all_readers_updated(self, s: str) -> bool:
    return self.sock[s].all_readers_updated()  # type: ignore
