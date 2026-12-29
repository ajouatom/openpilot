"""Exclusive evdev reader. No commands are accepted from HTTP or raw sockets."""
import fcntl
import os
from pathlib import Path
import select
import struct
import subprocess
import time
import uuid

from openpilot.cereal import messaging
from openpilot.system.memory_trace import FullGCTrace
from openpilot.selfdrive.carrot.bluetooth.model import LONG_ANY_GEAR, RUNTIME, CommandWriter, Decoder, address, atomic_json, config, read_json

EVENT = struct.Struct('@llHHi')
EVIOCGRAB = 0x40044590


def devices():
  result = {}
  for node in Path('/sys/class/input').glob('event*'):
    try:
      if (node / 'device/id/bustype').read_text().strip() != '0005':
        continue
      mac = address((node / 'device/uniq').read_text().strip())
      result[str(Path('/dev/input') / node.name)] = (mac, (node / 'device/name').read_text().strip())
    except (OSError, ValueError):
      continue
  return result


def open_input(path):
  try:
    fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK)
  except PermissionError:
    # Only a kernel-enumerated Bluetooth event node reaches this function.
    node = Path(path)
    if node.parent != Path('/dev/input') or not node.name.startswith('event') or not node.is_char_device():
      raise
    subprocess.run(['sudo', '-n', 'chgrp', 'gpio', str(node)], check=True, timeout=3, capture_output=True)
    subprocess.run(['sudo', '-n', 'chmod', 'g+rw', str(node)], check=True, timeout=3, capture_output=True)
    fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK)
  try:
    fcntl.ioctl(fd, EVIOCGRAB, 1)
    fcntl.ioctl(fd, 0x400445A0, struct.pack('i', 1))  # EVIOCSCLOCKID: CLOCK_MONOTONIC
    # Do not execute key/gesture fragments buffered before ownership began.
    while True:
      try:
        if not os.read(fd, EVENT.size * 64):
          break
      except BlockingIOError:
        break
    return fd
  except BaseException:
    os.close(fd)
    raise


def initial_buttons(fd):
  bitmap = bytearray(96)  # Linux KEY_MAX=0x2ff, including BTN_TOUCH.
  fcntl.ioctl(fd, 0x80604518, bitmap, True)  # EVIOCGKEY(96)
  return {key for key in range(768) if bitmap[key // 8] & (1 << (key % 8))}


def main():
  with FullGCTrace('carrot_bluetooth') as trace:
    run_reader(trace)


def run_reader(trace):
  RUNTIME.mkdir(parents=True, exist_ok=True)
  lock = (RUNTIME / 'reader.lock').open('w')
  fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
  sm = messaging.SubMaster(['carState', 'deviceState', 'selfdriveState'])
  opened = {}
  settings = config()
  last_reload = last_status = 0.0
  last_event = None
  last_events = {}
  recent_events = []
  errors = {}
  last_fire = {}
  learning = {}
  previously_enabled = was_started = False
  writer = CommandWriter(pm=messaging.PubMaster(['carrotButtons']))
  for channel in writer.events:
    writer.publish(channel)

  def emit(path, mac, decoder, tokens, now, input_time=None):
    nonlocal last_event
    device = settings['devices'][mac]
    testing = learning.get('address') == mac
    held = decoder.active_longs
    if hold_blocked and not testing:
      decoder.cancel_holds()
    for token in tokens:
      action = device['mapping'].get(token, 'none')
      reason = 'test' if testing else 'inactive'
      emitted = False
      if not testing and device['enabled'] and started and car_ok and not (token in held and hold_blocked and action not in LONG_ANY_GEAR) and \
         now - last_fire.get((mac, token), 0) >= 0.18:
        if token not in decoder.repeated:
          writer.attention(mac, action, now)
        if action != 'none':
          created = input_time if input_time is not None and action in ('blinkerLeft', 'blinkerRight') else now
          writer.send(mac, action, created, hold=f'{path}:{token}' if token in held else None, repeat=token in decoder.repeated)
          last_fire[mac, token] = now
          emitted, reason = True, 'sent'
      last_event = {'id': uuid.uuid4().hex, 'time': now, 'address': mac, 'button': token,
                    'action': action, 'emitted': emitted, 'reason': reason}
      last_events[mac] = last_event
      recent_events.append(last_event)
      del recent_events[:-128]
  try:
    while True:
      now = time.monotonic()
      sm.update(0)
      started = sm.alive['deviceState'] and sm['deviceState'].started
      car_ok = sm.alive['carState'] and sm.valid['carState'] and sm['carState'].canValid
      enabled = sm.alive['selfdriveState'] and sm['selfdriveState'].enabled
      cs = sm['carState']
      hold_blocked = (not started or not car_ok or not sm.alive['selfdriveState'] or cs.brakePressed or cs.gasPressed or
                      cs.gearShifter != 'drive' or bool(cs.buttonEvents) or (previously_enabled and not enabled))
      previously_enabled = enabled
      stationary = (sm.alive['deviceState'] and not sm['deviceState'].started) or (
        car_ok and abs(sm['carState'].vEgo) < 0.1 and sm.alive['selfdriveState'] and not sm['selfdriveState'].enabled)
      if now - last_reload >= 0.25:
        last_reload = now
        updated = config()
        previous_learning = learning
        learning = read_json(RUNTIME / 'learn.json', {}) or {}
        if not isinstance(learning, dict) or not isinstance(learning.get('until', 0), (int, float)) or learning.get('until', 0) < now:
          learning = {}
        available = devices()
        for path in list(opened):
          fd, mac, decoder = opened[path]
          old = settings['devices'].get(mac)
          new = updated['devices'].get(mac)
          wanted = new and (new['enabled'] or learning.get('address') == mac)
          learning_changed = (previous_learning.get('address') == mac) != (learning.get('address') == mac)
          if path not in available or not wanted or old != new or learning_changed:
            os.close(fd)
            del opened[path]
        settings = updated
        errors = {}
        for path, (mac, _name) in available.items():
          device = settings['devices'].get(mac)
          if path in opened or not device or not (device['enabled'] or learning.get('address') == mac):
            continue
          try:
            fd = open_input(path)
            try:
              decoder = Decoder(device['profile'], device['mapping'], learning.get('address') == mac, gestures=device.get('gestures'))
              if device.get('gestures') is not None:
                decoder.synchronize_pressed(initial_buttons(fd), time.monotonic())
              opened[path] = (fd, mac, decoder)
            except BaseException:
              os.close(fd)
              raise
          except (OSError, subprocess.SubprocessError) as exc:
            errors[mac] = str(exc)
      ready, _, _ = select.select([entry[0] for entry in opened.values()], [], [], 0.01)
      for path, (fd, mac, decoder) in list(opened.items()):
        if fd not in ready:
          emit(path, mac, decoder, decoder.flush(time.monotonic()), time.monotonic())
          continue
        try:
          data = os.read(fd, EVENT.size * 128)
          if not data or len(data) % EVENT.size:
            raise OSError('HID device disconnected or incomplete event')
        except BlockingIOError:
          continue
        except OSError:
          os.close(fd)
          del opened[path]
          continue
        now = time.monotonic()
        for _sec, _usec, kind, code, value in EVENT.iter_unpack(data):
          stamp = _sec + _usec / 1e6
          if not 0 <= now - stamp < 0.4:
            decoder.feed(0, 3, 0, now)
            continue
          emit(path, mac, decoder, decoder.feed(kind, code, value, stamp), now, input_time=stamp)
        emit(path, mac, decoder, decoder.flush(now), now)
      now = time.monotonic()
      writer.prune({mac for _, mac, _ in opened.values()
                    if settings['devices'][mac]['enabled'] and learning.get('address') != mac} if started and car_ok else set(), now,
                   {f'{path}:{token}' for path, (_, _, decoder) in opened.items() for token in decoder.active_longs})
      if started or was_started:
        writer.broadcast(now)
      was_started = started
      if now - last_status >= 0.2:
        last_status = now
        if trace.due(now):
          trace.report(now, devices=len(settings['devices']), opened=len(opened), recent=len(recent_events),
                       last_events=len(last_events), last_fire=len(last_fire), commands=sum(map(len, writer.events.values())),
                       pending_keys=sum(len(decoder.pending_keys) for _, _, decoder in opened.values()))
        atomic_json(RUNTIME / 'status.json', {'time': now, 'stationary': bool(stationary), 'started': bool(started),
                    'grabbed': sorted({entry[1] for entry in opened.values()}), 'errors': errors,
                    'last_event': last_event, 'last_events': last_events, 'recent_events': recent_events, 'learning': learning})
  finally:
    for fd, _, _ in opened.values():
      os.close(fd)
    lock.close()
    atomic_json(RUNTIME / 'status.json', {'time': time.monotonic(), 'stationary': False, 'grabbed': [], 'stopped': True})


if __name__ == '__main__':
  main()
