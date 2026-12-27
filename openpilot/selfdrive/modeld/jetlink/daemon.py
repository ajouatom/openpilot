"""USB gadget owner and Jetlink client, isolated from modeld's frame deadline."""
import fcntl
import gc
import json
import logging
import os
from pathlib import Path
import socket
import sys
import time

import numpy as np

from openpilot.common.jetlink_peer import classify_auto_peer, may_provision
from openpilot.common.jetson_model import is_jetson
from openpilot.selfdrive.modeld.jetlink import VENDOR
from openpilot.selfdrive.modeld.jetlink.link import (SOCKET, STATUS, REQUEST, REPLY, PacketReader, send, send_parts)
from openpilot.selfdrive.modeld.jetlink.phase import Publisher as PhasePublisher
from openpilot.selfdrive.modeld.jetlink.mac import prepare, PreparationDeferred
from openpilot.selfdrive.modeld.jetlink.compat import ProtocolChoice
from openpilot.selfdrive.modeld.jetlink.mobile import transport_mode, setup_gadget, MobileCable, AutoTransport, MobileLinkError
from openpilot.selfdrive.modeld.jetlink.power import UsbInputPower
from openpilot.selfdrive.modeld.jetlink.scheduling import UsbCompletionPriority
from openpilot.selfdrive.modeld.jetlink.contracts import JETSON_SPEC, model_name
from openpilot.selfdrive.modeld.jetlink.selection import ModelChanged, check_loaded
from openpilot.selfdrive.modeld.jetlink.startup import (CAPABILITY as BOOT_UPDATE_CAPABILITY, wait_for_boot_update,
                                                       RuntimeHandoff, ConnectionStartup, same_signed_release)
from jetlink.client import JetlinkClient
from jetlink.transport.base import LinkError, LinkTimeout
from jetlink.transport.ffs import FfsTransport

GADGET = '/sys/kernel/config/usb_gadget/jetlink'
ROLE = Path('/sys/class/power_supply/usb/typec_mode')
DATA_ROLE = Path('/sys/class/usbpd/usbpd0/current_dr')
TRANSPORT_MODE = 'usb'
SESSION_MODE = 'usb'
ACTIVE_UDC = None
SESSION_DETACHED = False
log = logging.getLogger('carrot.jetlink')
LAST_STATUS_EVENT = None
sys.path.insert(0, str(VENDOR.parents[1] / 'tools/jetlink'))
from hud_protocol import Publisher, HUD_MESSAGE
from hud_wifi import publisher as display_publisher, USB_CAPABILITY as HUD_USB_CAPABILITY
from hud_navi import CAPABILITY as NAVI_CAPABILITY, MESSAGE as NAVI_MESSAGE
from hud_navi import send_ready_after_reply, send_ready_during_inference, PUMP_CAPABILITY
from wifi_protocol import CAPABILITY as WIFI_CAPABILITY, Publisher as WifiPublisher


class UnsafeCleanupError(LinkError):
  pass


def update_affinity():
  from openpilot.common.params import Params
  onroad = Params().get_bool('IsOnroad') and Path('/sys/devices/system/cpu/cpu7/online').read_text().strip() == '1'
  # Keep USB completion and IPC work off modeld/DM's core7. Pinning the
  # reader there delayed runnable reads behind DM and blocked the host's
  # response write. Include the normal-priority watchdog in this placement.
  # Model/DM policies and the display children's separate policy are unchanged.
  cores = set(range(4))
  os.sched_setscheduler(0, os.SCHED_FIFO if onroad else os.SCHED_OTHER, os.sched_param(1 if onroad else 0))
  for thread in Path('/proc/self/task').iterdir():
    try:
      os.sched_setaffinity(int(thread.name), cores)
    except ProcessLookupError:
      pass


def publish_hud(client, publisher):
  # Packet construction/Cap'n Proto encoding is in the publisher child. These
  # scopes measure only snapshot access and synchronous writes on the USB owner.
  metrics = dict(display_snapshot_read_ms=0., display_hud_send_ms=0., display_media_read_ms=0.,
                 display_media_send_ms=0., display_hud_bytes=0, display_media_bytes=0)
  if publisher is not None:
    started = time.monotonic()
    try:
      packet = publisher.packet()
    except Exception:
      log.exception('display snapshot unavailable')
      return metrics
    ready = time.monotonic()
    metrics['display_snapshot_read_ms'] = (ready - started) * 1000
    if packet:
      client.t.send(HUD_MESSAGE, client._next_seq(), [packet])
      metrics['display_hud_bytes'] = len(packet)
    sent = time.monotonic()
    metrics['display_hud_send_ms'] = (sent - ready) * 1000
    # At most one small fragment per inference window. No video
    # decoding or unbounded stream draining occurs on the USB owner's thread.
    media = publisher.media_packet()
    ready = time.monotonic()
    metrics['display_media_read_ms'] = (ready - sent) * 1000
    if media:
      client.t.send(NAVI_MESSAGE, client._next_seq(), [media])
      metrics['display_media_bytes'] = len(media)
    metrics['display_media_send_ms'] = (time.monotonic() - ready) * 1000
  return metrics


def host_attached():
  global SESSION_DETACHED
  attached = _role_attached()
  if attached and ACTIVE_UDC is not None:
    try:
      attached = (Path('/sys/class/udc') / ACTIVE_UDC / 'state').read_text().strip() == 'configured'
    except OSError:
      # A selected active session must not treat unknown controller presence
      # as a working cable. Startup arbitration uses the transport's checks.
      attached = False
  if not attached and ACTIVE_UDC is not None:
    SESSION_DETACHED = True
  return attached


def _role_attached():
  if TRANSPORT_MODE == 'auto':
    try:
      return DATA_ROLE.read_text().strip() == 'ufp'
    except FileNotFoundError:
      # Older systems have no data-role attribute. Never substitute the power
      # role when a present attribute reports dfp or is unreadable.
      pass
    except OSError:
      return False
  try:
    if TRANSPORT_MODE in ('ios', 'android'):
      return DATA_ROLE.read_text().strip() == 'ufp'
    # CC orientation alone also detects eGPU/hub cables. Require the peer to
    # be a source/host: never seize the existing eGPU's USB role.
    return ROLE.read_text().strip().startswith('Source attached')
  except OSError:
    return False


def publish(status, spec=None, **extra):
  global LAST_STATUS_EVENT
  record = dict(state=status, updated=time.monotonic(), model=model_name(spec) if spec else 'App selection',
                sha256=spec.sha256 if spec else None,
                transport=SESSION_MODE if TRANSPORT_MODE == 'auto' else TRANSPORT_MODE,
                configured_transport=TRANSPORT_MODE, **extra)
  temporary = STATUS.with_suffix('.tmp')
  temporary.write_text(json.dumps(record))
  os.replace(temporary, STATUS)
  preparation = extra.get('preparation') or {}
  peer = extra.get('peer') or {}
  event = dict(state=status, stage=preparation.get('stage'), detail=str(extra.get('error') or '')[:300],
               message=str(preparation.get('message') or '')[:300], transport=record['transport'],
               host=peer.get('carrot_host'), source_commit=peer.get('carrot_source_commit'),
               loaded_sha256=peer.get('loaded'), requested_sha256=JETSON_SPEC.sha256 if is_jetson(peer) else record['sha256'])
  if event != LAST_STATUS_EVENT:
    from openpilot.common.swaglog import cloudlog
    # SwagLogger treats the presence of "error" as ERROR, even an empty string.
    severity = {'error': True} if status in ('retrying', 'blocked') else {}
    cloudlog.event('jetlinkConnectionState', **event, **severity)
    LAST_STATUS_EVENT = event


class CarrotTransport(FfsTransport):
  def enable_read_pipeline(self):
    from openpilot.cereal import messaging
    sm = messaging.SubMaster(['carState', 'carControl', 'selfdriveState'])
    end = time.monotonic() + 1.
    while time.monotonic() < end:
      sm.update(100)
    if not (all(sm.valid.values()) and all(sm.alive.values()) and sm['carState'].standstill
            and str(sm['carState'].gearShifter) == 'park' and sm['carState'].vEgo == 0
            and not sm['carControl'].enabled and not sm['selfdriveState'].active):
      raise ValueError('AIO diagnostic requires fresh Park/inactive state')
    from openpilot.selfdrive.modeld.jetlink.aio import load_library
    library = load_library()
    if library is not None:
      self._aio_library = library
      log.info('Jetson diagnostic: four 16KB AIO reads enabled')

  def _read_packet(self, buf):
    library = getattr(self, '_aio_library', None)
    if library is None:
      return super()._read_packet(buf)
    reader = getattr(self, '_aio_reader', None)
    if reader is None:
      from openpilot.selfdrive.modeld.jetlink.aio import Reader
      self._aio_reader = reader = Reader(self.ep_out, library)
    return reader.read_into(buf)

  def _finish_reads(self):
    reader = getattr(self, '_aio_reader', None)
    if reader is not None:
      reader.close()
      self._aio_reader = None

  def _configured(self):
    deadline = getattr(self, '_probe_deadline', None)
    if deadline is not None and time.monotonic() >= deadline:
      raise LinkTimeout('Auto USB discovery deadline expired')
    return super()._configured()

  def _write_timeout(self, default=None):
    timeout = super()._write_timeout(default)
    deadline = getattr(self, '_probe_deadline', None)
    if deadline is not None:
      remaining = deadline - time.monotonic()
      if remaining <= 0:
        raise LinkTimeout('Auto USB discovery deadline expired')
      return remaining if timeout is None else min(timeout, remaining)
    return timeout

  def recv(self, timeout=None):
    deadline = getattr(self, '_probe_deadline', None)
    if deadline is not None:
      remaining = deadline - time.monotonic()
      if remaining <= 0:
        raise LinkTimeout('Auto USB discovery deadline expired before HELLO receive')
      timeout = remaining if timeout is None else min(timeout, remaining)
    return super().recv(timeout)

  def _wait_for_host_ready(self):
    deadline = getattr(self, '_probe_deadline', None)
    if deadline is not None and time.monotonic() >= deadline:
      return False
    return super()._wait_for_host_ready()

  def close(self):
    reader = getattr(self, '_reader', None)
    watchdog = getattr(getattr(self, '_write_guard', None), 'thread', None)
    gadget = getattr(self, 'gadget', None)
    super().close()
    if getattr(getattr(self, '_aio_reader', None), 'context', None) is not None:
      raise UnsafeCleanupError('FunctionFS AIO cleanup incomplete; refusing to rebind')
    if any(thread is not None and thread.is_alive() for thread in (reader, watchdog)):
      raise UnsafeCleanupError('FunctionFS cleanup left an active reader/watchdog; refusing to rebind')
    if gadget is not None:
      try:
        bound = (Path(gadget) / 'UDC').read_text().strip()
      except OSError as exc:
        raise UnsafeCleanupError(f'Cannot verify FunctionFS controller cleanup: {exc}') from exc
      if bound:
        raise UnsafeCleanupError(f'FunctionFS controller remains bound to {bound}; refusing to rebind')

  def _widen_affinity(self):
    os.sched_setaffinity(0, set(range(min(4, os.cpu_count() or 1))))

  def _raise_reader_priority(self):
    # The short USB receive/copy worker is realtime, below modeld/DM.
    # Display workers remain normal priority. Existing camera/control/sensor
    # placements and priorities are untouched.
    os.sched_setscheduler(0, os.SCHED_FIFO, os.sched_param(1))


def serve_local(listener, client, peer, wifi=None):
  from blink_protocol import Sender as BlinkerSender
  publisher = display_publisher(client, peer, Publisher)
  phase = PhasePublisher()
  blinker = None
  try:
    blinker = BlinkerSender(client, peer)
    _serve_local(listener, client, peer, publisher, phase, wifi, blinker if blinker.enabled else None)
  finally:
    if blinker is not None:
      blinker.close()
    phase.close()
    if publisher is not None:
      publisher.close()


def _serve_local(listener, client, peer, publisher, phase, wifi=None, blinker=None):
  from openpilot.common.params import Params
  from openpilot.common.runtime_diagnostics import RuntimeDiagnostics
  from openpilot.common.swaglog import cloudlog
  params = Params()
  diagnostics = RuntimeDiagnostics('jetlinkd', cloudlog.event, peak_metric='usb_exchange_ms')
  from openpilot.selfdrive.modeld.jetlink.performance_log import PerformanceLog
  performance_log = PerformanceLog(cloudlog.event, peer, getattr(client.spec, 'sha256', None))
  from tools.jetlink.model_library import Client as ModelLibrary  # noqa: TID251 -- shared standalone host protocol
  library = ModelLibrary(peer)
  last_status = 0.
  last_ping = time.monotonic()
  telemetry_updated = 0.
  last_state_request = time.monotonic()
  hud_connected = None
  spec = client.spec
  usb_display = publisher is not None and (peer.get('carrot_host') != 'jetson' or peer.get(HUD_USB_CAPABILITY) is True)
  requested = True
  follows_app = peer.get('protocol') == 3 and may_provision(peer, session_mode())
  while host_attached():
    if follows_app and requested and params.get_bool('IsOffroad') and not params.get_bool('IsOnroad'):
      # The App's Use Model must not compete with our old ENGINE_REQ.
      # HELLO clears that request without dropping the physical cable.
      fresh_peer = client.hello()
      check_loaded(client, fresh_peer)
      requested = False
    if time.monotonic() - last_status >= 1:
      update_affinity()
      publish('ready', spec=spec, peer=peer, telemetry=client.last_state, telemetry_updated=telemetry_updated)
      last_status = time.monotonic()
    try:
      connection, _ = listener.accept()
    except TimeoutError:
      library.idle(client, params)
      if time.monotonic() - last_ping > (.2 if blinker is not None else 2):
        client.last_state = client.state()
        check_loaded(client, client.last_state)
        telemetry_updated = time.monotonic()
        last_ping = time.monotonic()
      if blinker is not None:
        blinker.send(client)
      if wifi is not None:
        wifi.send(client)
      if usb_display:
        publish_hud(client, publisher)
      continue
    with connection:
      connection.settimeout(.1 if blinker is not None else .5)
      from jetlink import deferred_map
      reader = PacketReader(REQUEST.size + spec.warped_nbytes + spec.wire_packed_nbytes + deferred_map.META.size)
      from openpilot.selfdrive.modeld.jetlink import shared_input
      shared = None
      first_request = True
      try:
        if not requested:
          check_loaded(client, client.state())
          result = client.ensure_engine(spec.sha256, spec.nbytes, frame_skip=spec.frame_skip, build_timeout=30)
          if result.to_dict() != spec.to_dict():
            raise ModelChanged('Jetlink model contract changed before local inference')
          requested = True
        from jetlink import output_projection as projection
        compact_reply = client.output_projection_available
        deferred_available = bool(getattr(client, 'deferred_map_available', False))
        hello = {'spec': spec.to_dict(), 'peer': peer, shared_input.CAPABILITY: shared_input.supported()}
        from jetlink import parallax_wire as px
        if spec.sha256 == px.MODEL_SHA:
          hello[px.CAPABILITY] = px.SPEC_SHA
        if compact_reply:
          hello[projection.IPC_CAPABILITY] = projection.descriptor()
        if deferred_available:
          hello[deferred_map.IPC_CAPABILITY] = deferred_map.descriptor()
        send(connection, json.dumps(hello).encode())
        while host_attached():
          loop_started, cpu_started = time.monotonic(), time.thread_time()
          if time.monotonic() - last_status >= 1:
            update_affinity()
            if publisher is not None:
              connected = bool((client.last_state or {}).get('carrot_hud_connected'))
              if connected != hud_connected:
                params.put_bool_nonblocking('ClusterHudConnected', connected)
                hud_connected = connected
            publish('ready', spec=spec, peer=peer, timings=list(client.last_timings),
                    telemetry=client.last_state, telemetry_updated=telemetry_updated,
                    navigation_tail=getattr(publisher, 'tail_stats', {}))
            last_status = time.monotonic()
          receive_started = time.monotonic()
          try:
            request = reader.receive(connection)
          except TimeoutError:
            if blinker is not None:
              blinker.send(client)
            if wifi is not None:
              wifi.send(client)
            if usb_display:
              publish_hud(client, publisher)
            client.last_state = client.state()
            check_loaded(client, client.last_state)
            telemetry_updated = time.monotonic()
            continue
          received = time.monotonic()
          if first_request and bytes(request) == shared_input.SETUP:
            first_request = False
            shared = shared_input.Reader.offer(connection, spec)
            send(connection, shared.nonce)
            continue
          first_request = False
          wire_request_bytes = 4 + len(request)
          nav_meta = None
          base_sizes = [REQUEST.size + spec.warped_nbytes + spec.wire_packed_nbytes]
          if shared is not None:
            base_sizes.append(shared_input.TOKEN.size)
          for base_size in base_sizes:
            if len(request) == base_size + deferred_map.META.size:
              nav_meta = deferred_map.META.unpack_from(request, base_size)
              request = request[:base_size]
              break
          shared_request = shared is not None and len(request) == shared_input.TOKEN.size
          if shared_request:
            frame, reset, source_sof, images, packed = shared.read(request)
          else:
            if len(request) != REQUEST.size + spec.warped_nbytes + spec.wire_packed_nbytes:
              raise ValueError('invalid local inference request')
            frame, reset, source_sof = REQUEST.unpack_from(request)
            images = np.frombuffer(request, np.uint8, spec.warped_nbytes, REQUEST.size).reshape(spec.warped_shape)
            packed = np.frombuffer(request, np.float32, spec.wire_packed_nelem, REQUEST.size + spec.warped_nbytes)
          if (reset not in range(8) or (reset & projection.IPC_FLAG and not compact_reply) or
              bool(reset & deferred_map.IPC_FLAG) != (nav_meta is not None) or
              (nav_meta is not None and not deferred_available)):
            raise ValueError('invalid reset flag')
          client.project_output = bool(reset & projection.IPC_FLAG)
          if not np.all(np.isfinite(packed)):
            raise ValueError('invalid local model context')
          started = time.monotonic()
          map_options = {'nav_metadata': nav_meta} if nav_meta is not None else {}
          # Output ownership needs fresh receiver health within 500 ms. The
          # usual 1 Hz display telemetry would repeatedly expire that lease.
          want_state = blinker is not None or time.monotonic() - last_state_request >= 1
          feed = getattr(client, '_view_source', None)
          if feed is not None:
            feed.sof = int(source_sof)
          seq = client.infer_begin(images, packed, frame, reset=bool(reset & 1),
                                   want_state=want_state, **map_options)
          if want_state:
            last_state_request = time.monotonic()
          sent = time.monotonic()
          if peer.get('carrot_host') == 'jetson':
            phase.sent(source_sof)
          phase_done = time.monotonic()
          map_bytes = client.flush_map() if nav_meta is not None else 0
          map_done = time.monotonic()
          display_metrics = {}
          early_media_ms = 0.
          early_media_bytes = 0
          if usb_display and peer.get(NAVI_CAPABILITY):
            display_metrics = publish_hud(client, publisher) or {}
            if peer.get('carrot_host') == 'jetson' and peer.get(PUMP_CAPABILITY) is True and not map_bytes:
              early_started = time.monotonic()
              early_media_bytes = send_ready_during_inference(client, publisher, sent)
              early_media_ms = (time.monotonic() - early_started) * 1000
          hud_done = time.monotonic()
          previous_state = client.last_state
          output = client.infer_end(seq)
          receive = getattr(getattr(client, 't', None), 'last_receive', None) or {}
          receive_metrics = {f'response_reader_{key}_max_ms': receive[key] * 1000
                             for key in ('prepare', 'read_wait', 'handoff') if key in receive}
          check_loaded(client, client.last_state)
          if client.last_state is not previous_state:
            telemetry_updated = time.monotonic()
          completed = time.monotonic()
          try:
            send_parts(connection, REPLY.pack(frame, *client.last_timings), output)
          finally:
            # Preserve the send/response split even when modeld already timed
            # out and the local reply raises BrokenPipeError.
            if completed - started > .05:
              log.warning('USB frame %d: send %.1f response %.1f IPC %.1f ms', frame,
                          (sent-started)*1000, (completed-sent)*1000, (time.monotonic()-completed)*1000)
          replied = time.monotonic()
          if feed is not None:
            feed.record(started, sent, completed, client)
          if blinker is not None:
            blinker.send(client)
          if usb_display and not peer.get(NAVI_CAPABILITY):
            display_metrics = publish_hud(client, publisher) or {}
          elif usb_display and not (peer.get('carrot_host') == 'jetson' and peer.get(PUMP_CAPABILITY) is True):
            # modeld already has its reply. Drain only a bounded ready tail;
            # never add these fragments before infer_end or delay its reply.
            send_ready_after_reply(client, publisher, fast_receiver=peer.get(PUMP_CAPABILITY) is True)
          tail_done = time.monotonic()
          if wifi is not None:
            wifi.send(client)
          finished = time.monotonic()
          # Record in rlog as well as stderr. Receive time includes normal idle
          # waiting; the reply tail may delay admission of the NEXT request.
          diagnostics.record(
            context={'frame_id': frame, 'usb_seq': seq},
            housekeeping_ms=(receive_started-loop_started)*1000,
            ipc_receive_ms=(received-receive_started)*1000,
            ipc_request_bytes=wire_request_bytes,
            ipc_shared_input=int(shared_request),
            request_parse_ms=(started-received)*1000,
            usb_send_ms=(sent-started)*1000,
            request_bytes=getattr(client, 'last_request_bytes', spec.infer_req_nbytes),
            phase_ms=(phase_done-sent)*1000,
            map_stage_ms=(map_done-phase_done)*1000,
            map_stage_bytes=map_bytes,
            map_deferred_used=int(nav_meta is not None and getattr(client, 'last_map_used', False)),
            hud_ms=(hud_done-phase_done)*1000,
            usb_response_ms=(completed-hud_done)*1000,
            # Same-frame totals: HUD overlaps server execution, so separate
            # aggregate maxima must never be added to estimate response latency.
            usb_exchange_ms=(completed-started)*1000,
            submit_to_response_ms=(completed-sent)*1000,
            display_early_media_ms=early_media_ms,
            display_early_media_bytes=early_media_bytes,
            ipc_reply_ms=(replied-completed)*1000,
            display_tail_ms=(tail_done-replied)*1000,
            wifi_tail_ms=(finished-tail_done)*1000,
            server_gpu_ms=client.last_timings[0]/1000,
            server_queue_ms=client.last_timings[1]/1000,
            server_total_ms=client.last_timings[2]/1000,
            loop_ms=(finished-loop_started)*1000,
            thread_cpu_ms=(time.thread_time()-cpu_started)*1000,
            **display_metrics,
            **receive_metrics,
          )
          performance_log.record(client.last_state, telemetry_updated, frame, seq, client.last_timings)
      except (ConnectionError, BrokenPipeError, ValueError) as exc:
        log.info('local client ended: %s', exc)
      finally:
        if shared is not None:
          shared.close()
    last_ping = time.monotonic()


def initial_protocol(mode):
  # The pinned Parallax server and its boot updater both speak v2. Avoid a
  # failed v3 HELLO and USB re-enumeration, retaining normal retry negotiation.
  from jetlink.parallax_wire import MODEL_SHA
  choice = ProtocolChoice()
  if mode == 'usb' and choice.automatic and JETSON_SPEC.sha256 == MODEL_SHA:
    choice.version = 2
  return choice


def main():
  global TRANSPORT_MODE, SESSION_MODE, ACTIVE_UDC, SESSION_DETACHED
  logging.basicConfig(level=logging.INFO)
  preference = transport_mode()
  # Direct USB starts with the Mac v3 handshake even when a v2 Jetson model is pinned.
  TRANSPORT_MODE = 'usb' if preference == 'direct' else preference
  if TRANSPORT_MODE == 'off':
    log.info('Jetlink disabled until restart')
    return
  SESSION_MODE = TRANSPORT_MODE
  ACTIVE_UDC, SESSION_DETACHED = None, False
  protocol = initial_protocol(preference)
  if TRANSPORT_MODE in ('ios', 'android'):
    if protocol.version != 3:
      raise ValueError('Phone Jetlink mode requires protocol 3')
    protocol.automatic = False
  # Like modeld, do not let cyclic GC scan the manager's inherited object graph
  # while an inference reply is due. Collect between USB sessions instead.
  gc.disable()
  # The manager forks us with its large, long-lived Python object graph.
  # Session cleanup must not dirty all those shared pages on the first plug-in.
  # Freeze only once, before creating any USB session; new session cycles still
  # participate in the existing between-session collections below.
  gc.freeze()
  os.sched_setscheduler(0, os.SCHED_OTHER, os.sched_param(0))
  os.sched_setaffinity(0, set(range(min(4, os.cpu_count() or 1))))
  lock = open('/dev/shm/carrot-jetlink.lock', 'w')
  fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
  Path(SOCKET).unlink(missing_ok=True)
  listener = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
  listener.bind(SOCKET)
  os.chmod(SOCKET, 0o600)
  listener.listen(1)
  listener.settimeout(.05)
  peer = None
  owner = cable = None
  cleanup_error = None
  usb_probes = 0
  usb_mode = None
  tcp_seen = False
  mobile_unavailable = False
  startup = ConnectionStartup()
  usb_power = UsbInputPower()
  try:
    while True:
      usb_power.step()
      update_affinity()
      if cleanup_error:
        publish('blocked', peer=None, error=cleanup_error)
        time.sleep(1)
        continue
      if SESSION_DETACHED or not host_attached():
        from openpilot.common.params import Params
        road_params = Params()
        startup.absent(offroad=road_params.get_bool('IsOffroad'), onroad=road_params.get_bool('IsOnroad'))
        if owner is not None or cable is not None:
          cleanup_error = close_resources(cable, owner)
          owner = cable = None
        peer = None
        SESSION_MODE = TRANSPORT_MODE
        usb_probes, usb_mode, tcp_seen = 0, None, False
        mobile_unavailable = False
        ACTIVE_UDC, SESSION_DETACHED = None, False
        # Forget a previous host's wire choice after a physical detach.
        protocol = initial_protocol(preference)
        if TRANSPORT_MODE in ('ios', 'android'):
          protocol.automatic = False
        if cleanup_error:
          continue
        hint = {}
        if TRANSPORT_MODE in ('auto', 'ios', 'android'):
          hint['preparation'] = {'stage': 'usb-role', 'message': 'Phone must host USB; use a powered USB 3 hub or adapter'}
        publish('waiting', peer=peer, **hint)
        time.sleep(1)
        continue
      client = None
      park_feed = view_process = None
      wifi = None
      transport = None
      usb_priority = UsbCompletionPriority()
      preparing = False
      handed_off = False
      startup.begin(time.monotonic())
      try:
        publish('connecting', peer=peer, protocol=protocol.version)
        gc.collect()
        if owner is None:
          # Optional iOS networking must not make existing bulk USB depend on
          # NCM, dnsmasq or a firewall backend. Cleanup is verified below first.
          publish('connecting', peer=peer, preparation={'stage': 'usb-setup'})
          setup_gadget('usb' if mobile_unavailable else TRANSPORT_MODE)
          udc = next(Path('/sys/class/udc').iterdir()).name
          owner = CarrotTransport('/dev/ffs-jetlink', gadget=GADGET, udc=udc)
          if TRANSPORT_MODE in ('auto', 'ios') and not mobile_unavailable:
            cable = MobileCable(owner)
            publish('connecting', peer=peer, preparation={'stage': 'network-setup'})
            cable.start()
            if TRANSPORT_MODE == 'auto':
              log.warning('%s', AutoTransport.diagnostic)
        else:
          udc = owner.bound_udc
        transport = owner
        if TRANSPORT_MODE == 'auto' and usb_mode is not None:
          SESSION_MODE = usb_mode
        elif TRANSPORT_MODE in ('auto', 'ios') and not mobile_unavailable:
          limit = 2 if protocol.automatic else 1
          arbitration = (AutoTransport(owner, cable, allow_usb=not tcp_seen,
                                       grace=AutoTransport.RETRY_GRACE if usb_probes >= limit else None)
                         if TRANSPORT_MODE == 'auto' else None)
          while host_attached():
            try:
              if arbitration is not None:
                transport, SESSION_MODE = arbitration.accept(timeout=1.)
                if transport is owner and usb_probes >= limit:
                  usb_probes = 0
                if transport is not owner:
                  # A decisive dial locks this attachment to NCM even if its
                  # HELLO fails or the App takes a long time to redial.
                  tcp_seen = True
              else:
                transport = cable.accept(timeout=1.)
              break
            except (TimeoutError, LinkTimeout):
              message = ''
              if arbitration:
                message = ('NCM selected; waiting for the App to redial, without USB probing' if tcp_seen else
                           arbitration.fallback_diagnostic if usb_probes >= limit else arbitration.diagnostic)
              hint = {'preparation': {'stage': 'transport-selection', 'message': message}} if arbitration else {}
              publish('connecting', peer=None, protocol=protocol.version, **hint)
          else:
            raise LinkError('Cable disconnected before a transport was selected')
        wire_protocol = protocol
        if session_mode() == 'ios':
          if not protocol.automatic and protocol.version != 3:
            raise ValueError('Selected iOS cable requires protocol 3')
          wire_protocol = ProtocolChoice('3')
        transport.protocol_version = wire_protocol.version
        from openpilot.common.big_model_catalog import lab_active
        if transport is owner and wire_protocol.version == 2 and lab_active():
          from jetlink.park_client import ParkFeed
          park_feed = ParkFeed()
        client = JetlinkClient(transport, name='carrot-jetlink', allow_output_projection=True, shadow_view_source=park_feed,
                               allow_request_chunks=os.getenv('JETLINK_REQUEST_CHUNKS', '1') != '0')
        if TRANSPORT_MODE == 'auto' and transport is owner and usb_mode is None and not mobile_unavailable:
          usb_probes += 1
          publish('connecting', peer=None, preparation={'stage': 'usb-probe',
                  'message': f'Bounded USB HELLO probe {usb_probes}/{limit}, protocol {wire_protocol.version} (3 seconds); failure re-enumerates NCM'})
          peer = probe_usb(client, wire_protocol)
        else:
          peer = greet(client, wire_protocol)
        preparing = True
        if TRANSPORT_MODE == 'auto':
          selected = classify_auto_peer(peer, 'tcp' if transport is not owner else 'usb')
          if selected is None and transport is owner and legacy_usb_peer(peer):
            selected = 'usb'
          if selected is None:
            raise ValueError('Unrecognized Jetlink App HELLO on the selected auto transport')
          SESSION_MODE = selected
          if transport is owner:
            usb_mode = selected
        speed = (Path('/sys/class/udc') / udc / 'current_speed').read_text().strip()
        validate_speed(speed, TRANSPORT_MODE, peer=peer, selected=session_mode())
        ACTIVE_UDC = udc
        if peer.get(WIFI_CAPABILITY) is True:
          # No network is needed to confirm a matching signed pin. Keep
          # provisioning in the worker and pump it during normal operation.
          # Unknown, changed, USB-only and development pins retain the wait.
          started = time.monotonic()
          wait_wifi = not same_signed_release(peer)
          wifi = WifiPublisher()
          wifi.send(client, initial=wait_wifi)
          log.info('jetlink_boot wifi_wait=%s seconds=%.3f gate=%s', wait_wifi, time.monotonic()-started,
                   peer.get(BOOT_UPDATE_CAPABILITY) is True)
        wait_for_boot_update(client, peer, wifi, host_attached, publish)
        publish('loading', peer=peer)
        from openpilot.common.params import Params
        params = Params()
        last_progress = 0.

        def progress(stage, fraction, message, current_peer=peer):
          nonlocal last_progress
          if time.monotonic() - last_progress >= 1:
            publish('loading', peer=current_peer, preparation={'stage': stage, 'fraction': fraction, 'message': str(message)[:160]})
            last_progress = time.monotonic()

        peer = wait_for_selection(client, peer, progress)
        prepare(client, peer, lambda current=params: current.get_bool('IsOffroad') and not current.get_bool('IsOnroad'),
                host_attached, progress, mode=session_mode())
        spec = client.spec
        if spec is None:
          raise ValueError('Jetlink preparation completed without a model spec')
        # Volatile parked diagnostic only until native cancellation/latency is
        # verified. Other peers and all ordinary boots retain serial reads.
        if (peer.get('carrot_host') == 'jetson' and transport is owner
            and Path('/dev/shm/carrot-jetlink-aio-test').is_file()):
          owner.enable_read_pipeline()
        # Warm independently of camera/modeld; every real session resets state.
        usb_priority.start(peer, bulk_usb=transport is owner)
        from jetlink import parallax_wire as px
        if px.V8 and spec.sha256 == px.MODEL_SHA and params.get_int('CarrotCruiseMode') in (1, 2, 3):
          from openpilot.selfdrive.modeld.jetlink.noo_v8 import warm_parallax
          log.warning('Jetlink v8 synthetic Parallax warmup before IPC: %s', warm_parallax(client))
        else:
          for frame in range(10):
            client.infer(np.zeros(spec.warped_shape, np.uint8), np.zeros(spec.wire_packed_nelem, np.float32), frame, reset=True)
        log.info('Jetlink ready: %s', peer)
        startup.ready_once = True
        if (park_feed is not None and park_feed.sock is not None and getattr(client, '_views_negotiated', False)
            and peer.get('carrot_host') == 'jetson' and transport is owner):
          try:
            import subprocess
            view_process = subprocess.Popen([sys.executable, '-B', '-m', 'openpilot.selfdrive.modeld.jetlink.owner_views',
                                             str(os.getpid()), str(peer['carrot_source_commit'])],
                                            stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
          except Exception:
            log.warning('Optional owner view observer unavailable')
        serve_local(listener, client, peer, wifi)
      except RuntimeHandoff as exc:
        handed_off = True
        log.info('%s', exc)
        publish('connecting', peer=peer, preparation={'stage': 'runtime-handoff'})
      except PreparationDeferred as exc:
        log.info('%s', exc)
        publish('loading', peer=peer, preparation={'stage': 'waiting', 'message': str(exc)})
      except UnsafeCleanupError as exc:
        log.exception('Jetlink constructor cleanup was unsafe')
        cleanup_error = f'Unsafe Jetlink cleanup; restart/reboot offroad before retrying: {exc}'[:300]
        publish('blocked', peer=None, error=cleanup_error)
      except MobileLinkError as exc:
        log.exception('Jetlink cable setup failed')
        if TRANSPORT_MODE == 'auto' and not mobile_unavailable:
          mobile_unavailable = True
          error = str(exc) if '[adb-handoff:' in str(exc) else f'iOS/NCM unavailable; retrying bulk USB after verified cleanup: {exc}'
          publish('retrying', peer=None, error=error[:300])
        else:
          publish('retrying', peer=None, error=str(exc)[:300])
      except Exception as exc:
        if startup.waiting(exc, now=time.monotonic(), preparing=preparing):
          log.info('Waiting for initial Jetlink handshake: %s', exc)
          publish('connecting', peer=peer, error=str(exc)[:300], preparation={'stage': 'waiting-host'})
        else:
          log.exception('Jetlink connection failed')
          publish('retrying', peer=peer, error=str(exc)[:300])
      finally:
        if park_feed is not None:
          park_feed.close()
        if view_process is not None and view_process.poll() is None:
          try:
            view_process.terminate()
            view_process.wait(timeout=.2)
          except Exception:
            pass
        ACTIVE_UDC = None
        if client is not None and client.last_state is not None and 'carrot_hud_connected' in client.last_state:
          from openpilot.common.params import Params
          try:
            Params().put_bool_nonblocking('ClusterHudConnected', False)
          except Exception:
            log.exception('Jetlink HUD cleanup failed')
        cleanup_error = close_resources(usb_priority, wifi, client) or cleanup_error
        if client is None and transport is not owner:
          cleanup_error = close_resources(transport) or cleanup_error
        if TRANSPORT_MODE not in ('auto', 'ios'):
          if client is None:
            cleanup_error = close_resources(owner) or cleanup_error
          owner = None
        elif transport is owner or cable is None or getattr(cable, 'listener', None) is None:
          # Failed startup is not a valid persistent listener. Do not retry a
          # gadget whose cleanup could not prove the previous owner is gone.
          cleanup_error = close_resources(cable, owner) or cleanup_error
          cable = owner = None
        peer = None
        SESSION_MODE = TRANSPORT_MODE
      time.sleep(.25 if handed_off and TRANSPORT_MODE == 'usb' else 2)
  finally:
    close_resources(cable, owner, listener)
    Path(SOCKET).unlink(missing_ok=True)
    publish('stopped')


def close_resources(*resources):
  """Log every cleanup failure; caller must block rather than reclaim unsafely."""
  failures = []
  for resource in resources:
    if resource is not None:
      try:
        resource.close()
      except Exception as exc:
        log.exception('Jetlink %s cleanup failed', type(resource).__name__)
        failures.append(f'{type(resource).__name__}: {exc}')
  return ('Unsafe Jetlink cleanup; restart/reboot offroad before retrying: ' + '; '.join(failures))[:300] if failures else None


def session_mode():
  return SESSION_MODE if TRANSPORT_MODE == 'auto' else TRANSPORT_MODE


def legacy_usb_peer(peer):
  if not (isinstance(peer, dict) and type(peer.get('protocol')) is int and peer['protocol'] in (2, 3)):
    return False
  # The signed-update bootstrap intentionally has no inference backend/device.
  # It must reach Wi-Fi provisioning and wait_for_boot_update before model setup.
  if peer.get('carrot_host') == 'jetson' and peer.get(BOOT_UPDATE_CAPABILITY) is True:
    return True
  return (peer.get('carrot_host') in (None, 'jetson') and peer.get('backend') == 'trt'
          and isinstance(peer.get('device'), str) and 'orin' in peer['device'].lower())


def probe_usb(client, protocol, timeout=3.):
  """Bound endpoint readiness, every write and HELLO receive; never parallel TCP."""
  client.t._probe_deadline = time.monotonic() + timeout
  try:
    return greet(client, protocol, timeout=timeout)
  finally:
    client.t._probe_deadline = None


def validate_speed(speed, mode, peer=None, selected=None):
  accepted = ('super-speed', 'super-speed-plus')
  phone_or_mac = mode in ('ios', 'android')
  if mode == 'auto':
    path = 'tcp' if selected == 'ios' else 'usb'
    phone_or_mac = classify_auto_peer(peer, path) is not None
  if phone_or_mac:
    accepted += ('high-speed',)
  if speed not in accepted:
    raise RuntimeError(f'Unsupported USB speed {speed!r} for {mode}; use a USB 3 data cable')
  if mode == 'auto' and speed == 'high-speed':
    log.warning('Recognized %s App is using USB 2; real-time throughput is not guaranteed', selected)


def wait_for_selection(client, peer, progress):
  if peer.get('protocol') != 3 or not may_provision(peer, session_mode()):
    return peer
  while peer.get('loaded') is None:
    if not host_attached():
      raise PreparationDeferred('Jetlink host disconnected before App model preparation')
    progress('app-selection', None, 'With ignition off, select Use Model in the Jetlink App')
    time.sleep(1)
    current = client.state()
    if not isinstance(current, dict) or 'loaded' not in current:
      raise ValueError('Jetlink App did not report its loaded model')
    peer = dict(peer, loaded=current['loaded'])
  return peer


def greet(client, protocol, timeout=None):
  try:
    return client.hello() if timeout is None else client.hello(timeout=timeout)
  except LinkError:
    attempted = protocol.version
    protocol.handshake_failed()
    log.warning('Jetlink HELLO failed using protocol %d; next fresh session will use %d',
                attempted, protocol.version)
    raise


if __name__ == '__main__':
  main()
