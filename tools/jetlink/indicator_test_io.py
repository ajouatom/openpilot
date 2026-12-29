"""Round trip the device's cereal payloads without opening any live sockets."""
import json
from types import SimpleNamespace

from openpilot.cereal import log
from openpilot.selfdrive.carrot.indicator_messages import decode_packet, feedback_packet, indicator_state


def capture(sink=None):
  def send(service, msg):
    with log.Event.from_bytes(msg.to_bytes()) as parsed:
      assert parsed.valid and parsed.which() == service
      if sink:
        sink(indicator_state(getattr(parsed, service), parsed.logMonoTime / 1e9))
  return lambda services: SimpleNamespace(send=send)


def feedback(value, kick):
  if kick:
    return feedback_packet({'available': True, 'accepted_id': None, 'first_sent': None, **value})
  return json.dumps(value).encode()


def command(raw, kick):
  return decode_packet(raw) if kick else json.loads(raw)
