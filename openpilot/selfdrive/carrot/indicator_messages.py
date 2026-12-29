"""Local indicator IPC. USB and BLE adapters keep their existing wire format."""
from capnp import KjException

from openpilot.cereal import log
from openpilot.selfdrive.carrot.control_messages import event, number, read_tap, text, write_tap


def read_signal(signal, stamp):
  return {'id': signal.id, 'time': signal.time, 'direction': signal.direction, 'route': signal.route,
          'confirmed': signal.confirmed, 'tap': read_tap(signal.tap)}


def indicator_message(kick, stamp, journal, hold, device=None, signal=None):
  name = 'carrotKickIndicator' if kick else 'carrotIndicator'
  msg = event(name, stamp)
  state = getattr(msg, name)
  if device:
    state.device = device
  if signal:
    state.signal.id, state.signal.time = signal['id'], signal['time']
    state.signal.direction, state.signal.route = signal['direction'], signal['route']
    state.signal.confirmed = signal['confirmed']
    write_tap(state.signal.tap, signal.get('tap'))
  mask = journal.get('mask', journal.get('direction'))
  if type(mask) is int and mask in (1, 2, 3):
    state.mask = mask
    state.maskTime = number(journal.get('time'))
  if hold:
    state.mode, state.fingerprint = hold['mode'], hold['fingerprint']
    state.direction, state.override = hold['direction'] or '', hold['override']
    write_tap(state.tap, hold.get('tap'))
    if 'native_start' in hold:
      state.nativeStart = hold['native_start']
  return msg


def indicator_state(state, stamp):
  result = {'stamp': stamp, 'mode': state.mode, 'fingerprint': state.fingerprint, 'direction': state.direction or None,
            'override': state.override, 'tap': read_tap(state.tap), 'mask': state.mask, 'time': state.maskTime}
  if state._has('device'):
    result['device'] = state.device.to_dict()
  if state._has('signal'):
    result['signal'] = read_signal(state.signal, stamp)
  if state.nativeStart.direction:
    result['native_start'] = {'time': state.nativeStart.time, 'request': state.nativeStart.request,
                              'direction': state.nativeStart.direction}
  return result


# Kick has one private, lifetime-bound SOCK_SEQPACKET pair. Keep that ownership
# boundary and the peer EOF signal. Both directions carry typed cereal Events.
KICK_LIMIT = 8192


def intent(value):
  return {'id': text(value.get('id'), 100), 'time': number(value.get('time')), 'direction': text(value.get('direction')),
          'device': text(value.get('device')), 'source': text(value.get('source'))}


def kick_packet(value):
  msg = event('carrotKick', value['stamp'])
  request = msg.carrotKick
  request.ok = value['ok']
  if value['hold'] is not None:
    request.hold = intent(value['hold'])
  request.events = [intent(item) for item in value['events'][-4:]]
  request.devices = value['devices']
  request.tbtLaneRequest = value.get('tbt_lane_request') or ''
  request.origin, request.phase = value.get('indicator_origin') or '', value.get('tbt_phase') or ''
  request.turnPhase = value.get('turn_phase') or ''
  packet = msg.to_bytes()
  if len(packet) > KICK_LIMIT:
    raise ValueError('oversize Kick message')
  return packet


def feedback_packet(value):
  msg = event('carrotKickFeedback', value['stamp'])
  feedback = msg.carrotKickFeedback
  feedback.state, feedback.available = value['state'], value['available']
  feedback.acceptedId, feedback.firstSent = value['accepted_id'] or '', value['first_sent'] or 0.
  return msg.to_bytes()


def decode_packet(data, *, feedback=False):
  try:
    with log.Event.from_bytes(data, traversal_limit_in_words=8192) as msg:
      if not msg.valid or msg.which() != ('carrotKickFeedback' if feedback else 'carrotKick'):
        return {}
      stamp = msg.logMonoTime / 1e9
      if feedback:
        value = msg.carrotKickFeedback
        return {'stamp': stamp, 'state': value.state, 'available': value.available, 'accepted_id': value.acceptedId or None,
                'first_sent': value.firstSent or None}
      value = msg.carrotKick
      if len(value.events) > 4 or len(value.devices) > 64:
        return {}
      return {'stamp': stamp, 'ok': value.ok, 'events': [e.to_dict() for e in value.events],
              'hold': value.hold.to_dict() if value._has('hold') else None, 'devices': list(value.devices),
              'tbt_lane_request': value.tbtLaneRequest or None, 'indicator_origin': value.origin or None, 'tbt_phase': value.phase, 'turn_phase': value.turnPhase}
  except (KjException, ValueError, TypeError, OverflowError):
    return {}
