"""In-memory conflate socket, still using the production cereal encoders/readers."""
from openpilot.common.control_io import ControlIO
from openpilot.selfdrive.carrot import assistant_publisher
from openpilot.selfdrive.carrot.assistant_speed import AssistantSpeed
from openpilot.selfdrive.carrot.bluetooth.model import CommandWriter, read_json


class Socket:
  raw = None

  def send(self, name, msg):
    assert msg.which() == name
    self.raw = msg.to_bytes()

  def receive(self, *, non_blocking):
    assert non_blocking
    raw, self.raw = self.raw, None
    return raw


def connect_lane(lane, io):
  from openpilot.selfdrive.carrot.control_messages import Latest
  from openpilot.selfdrive.carrot.indicator_messages import indicator_message, indicator_state
  sock, indicator = Socket(), Socket()
  records = Latest('carrotIndicator', indicator_state, io.clock, sock=indicator)

  def publish():
    sock.send('carrotAssistant', assistant_publisher.build(lane.root, io.clock()))
    device = read_json(lane.root / 'indicator-device.json', {})
    signal = read_json(lane.root / 'signal.json', {})
    indicator.send('carrotIndicator', indicator_message(False, io.clock(), {}, None, device, signal))

  io.every(publish)
  lane.bind_cereal(io, lambda: records.get(.6, {}), sock=sock)


def connect_button(button, io):
  sock = Socket()
  writer = CommandWriter(button.path.parent, pm=sock)
  button.bind_cereal(clock=io.clock, sock=sock)

  def publish():
    value = read_json(button.path, {})
    events = value.get('events', [value])
    writer.events[button.channel] = [dict(e, repeat=False) for e in events if 'id' in e]
    writer.broadcast(io.clock())
  io.every(publish)
  return publish


class SpeedHarness(AssistantSpeed):
  def service(self, params):
    if self.inputs is None:
      self.sock, self.io = Socket(), ControlIO(self.clock)
      self.bind_cereal(self.io, params, sock=self.sock)
    self._feedback(params)
    stamp = self.clock()
    self.gap_settings.read = lambda: self._gap(params)
    try:
      self.gap_settings.refresh()
    except OSError:
      pass
    self.sock.send('carrotAssistant', assistant_publisher.build(self.root.parent, stamp))
    self.poll()
