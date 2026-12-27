"""Data for other programs, checked against the Python that served it before.

feeds.py <feed_forms> [<feed_publisher> <carrot-collector> <stream_host>]

First every encoder alone, on random messages. Then the whole way: a publisher, the
collector, the web and several programs at once. Needs the openpilot environment.
"""
import asyncio
import json
import math
import os
import random
import signal
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

import aiohttp

from openpilot.cereal import log
from openpilot.selfdrive.carrot.realtime.compact_state import (
  SERVICE_SCHEMAS, compact_service_interval, encode_carrot_state_batch, encode_carrot_state_frame,
)
from openpilot.selfdrive.carrot.realtime.raw_protocol import (
  build_raw_hello, build_raw_multiplex_hello, encode_raw_multiplex_frame,
)
from openpilot.selfdrive.carrot.realtime.raw_services import DEFAULT_RAW_SERVICES
from openpilot.selfdrive.carrot.realtime.transports.camera_ws import CameraWsHub

NEW = ["accelerometer", "gyroscope", "gpsLocation", "carOutput", "onroadEvents", "driverAssistance",
       "driverMonitoringState", "drivingModelData", "navInstruction", "navRoute", "pandaStates", "uiDebug"]
INTS = {f"{sign}int{bits}": ((0, 2**bits - 1) if sign else (-2**(bits - 1), 2**(bits - 1) - 1))
        for sign in ("", "u") for bits in (8, 16, 32, 64)}
TEXTS = ["", "당근 길", "a\"b\\c\n", "가" * 200]
FLOATS = [0.0, -0.0, 0.125, 0.005, -0.015, 1e-7, 327.675, 1e6, 3.4e38, math.nan, math.inf, -math.inf]
LISTS = {name for name, field in log.Event.schema.fields.items()
         if field.proto.which() == "slot" and field.proto.slot.type.which() == "list"}
rng = random.Random(1)


def number(kind):
  if kind == "bool":
    return rng.random() < 0.5
  if kind in INTS:
    low, high = INTS[kind]
    return rng.choice([0, 1, low, high, rng.randint(low, high), rng.randint(0, 100)])
  if rng.random() < 0.3:
    return rng.choice(FLOATS)
  return rng.uniform(-400, 400)


def value(kind, schema, depth):
  if kind == "text":
    return rng.choice(TEXTS)
  if kind == "data":
    return rng.randbytes(5)
  if kind == "enum":
    return rng.choice(list(schema.enumerants))
  return number(kind)


def fill(builder, depth=0):
  """Random values in most fields. Of a union only the last member stays."""
  for name, field in builder.schema.fields.items():
    if rng.random() < 0.15 or depth > 5:
      continue
    if field.proto.which() == "group":
      fill(getattr(builder, name) if field.proto.discriminantValue == 0xffff else builder.init(name), depth + 1)
      continue
    slot = field.proto.slot.type
    kind = slot.which()
    if kind in ("void", "anyPointer", "interface"):
      continue
    if kind == "struct":
      fill(builder.init(name), depth + 1)
    elif kind == "list":
      item = slot.list.elementType.which()
      values = builder.init(name, rng.choice([0, 1, 3, 33, 70]) if depth < 2 else rng.choice([0, 1, 2]))
      for index in range(len(values)):
        if item == "struct":
          fill(values[index], depth + 1)
        elif item != "list":
          values[index] = value(item, field.schema.elementType if item == "enum" else None, depth)
    else:
      setattr(builder, name, value(kind, field.schema if kind == "enum" else None, depth))


def message(service, fields=True):
  event = log.Event.new_message(valid=rng.random() < 0.5, logMonoTime=rng.randrange(2**64))
  if service in LISTS:
    for item in event.init(service, 3):
      fill(item)
  elif fields:
    fill(event.init(service))
  else:
    event.init(service)
  return event.to_bytes()


def plain(slot, item):
  """What the JSON form should hold for one value."""
  kind = slot.which()
  if kind == "struct":
    return tree(item)
  if kind == "list":
    return [plain(slot.list.elementType, entry) for entry in item]
  if kind == "enum":
    return str(item)
  if kind in ("int64", "uint64"):
    return str(item)
  if kind in ("float32", "float64"):
    return item if math.isfinite(item) else None
  return None if kind == "void" else item


def tree(reader):
  result = {}
  for name, field in reader.schema.fields.items():
    if field.proto.discriminantValue != 0xffff and reader.which() != name:
      continue
    if field.proto.which() == "group":
      result[name] = tree(getattr(reader, name))
      continue
    slot = field.proto.slot.type
    if slot.which() in ("data", "anyPointer", "interface"):
      continue
    written = slot.which() != "struct" or reader._has(name)
    result[name] = plain(slot, getattr(reader, name)) if written else None
  return result


def same(left, right, path):
  if isinstance(left, float) and isinstance(right, (int, float)):
    # JSON carries the shortest text that gives the same 32-bit float.
    assert left == right or struct.pack("f", left) == struct.pack("f", right), (path, left, right)
  elif isinstance(left, dict):
    assert left.keys() == right.keys(), (path, left.keys() ^ right.keys())
    for name in left:
      same(left[name], right[name], f"{path}.{name}")
  elif isinstance(left, list):
    assert len(left) == len(right), path
    for index, pair in enumerate(zip(left, right, strict=True)):
      same(*pair, f"{path}[{index}]")
  else:
    assert left == right, (path, left, right)


def record(service, event=b""):
  return bytes([len(service)]) + service.encode() + struct.pack("<I", len(event)) + event


def expected(service, event, sequence):
  try:
    with log.Event.from_bytes(event) as reader:
      return encode_carrot_state_frame(service, getattr(reader, service), sequence)
  except (OverflowError, struct.error):
    return b""  # The earlier web dropped a frame that does not fit as well.


def encoders(program):
  """The compact and the JSON form of random messages, against Python."""
  process = subprocess.Popen([program], stdin=subprocess.PIPE, stdout=subprocess.PIPE)
  read = lambda: process.stdout.read(struct.unpack("<I", process.stdout.read(4))[0])
  sequence = frames = 0
  readings = sorted(set(DEFAULT_RAW_SERVICES) | set(SERVICE_SCHEMAS)) + NEW
  for turn in range(200):
    for service in readings:
      sequence = sequence + 1 & 0xffff
      event = message(service, turn > 0)
      process.stdin.write(record(service, event))
      process.stdin.flush()
      compact, text = read(), read()
      if service in SERVICE_SCHEMAS:
        want = expected(service, event, sequence)
        assert compact == want, (service, turn, compact.hex(), want.hex())
        frames += bool(want)
      got = json.loads(text)
      with log.Event.from_bytes(event) as reader:
        assert (got["service"], got["log_mono_time"], got["valid"]) == (service, str(reader.logMonoTime), reader.valid)
        data = getattr(reader, service)
        same([tree(item) for item in data] if service in LISTS else tree(data), got["data"], service)
  process.stdin.close()
  assert process.wait(5) == 0
  print(f"{frames} compact frames and {sequence} JSON messages equal Python's")


def picture(service, frame_id, key):
  event = log.Event.new_message(valid=True)
  frame = event.init(service)
  frame.width, frame.height = 1928, 1208
  frame.header = bytes.fromhex("000000016742c01eda0a36c0440000000168ce0fc8") if key else b""
  frame.data = b"\0\0\0\1" + (b"\x65" if key else b"\x41") + rng.randbytes(40000)
  index = frame.init("idx")
  index.frameId, index.encodeId, index.segmentId = frame_id, frame_id + 5, frame_id + 7
  index.type, index.flags = "qcameraH264", 8 if key else 0
  return event.to_bytes()


async def whole_way(publisher, collector, host):
  queues = {key: item for key, item in os.environ.items()}
  assert queues["OPENPILOT_PREFIX"].startswith("cw-test-")
  clean = {key: item for key, item in queues.items() if key != "OPENPILOT_PREFIX"}
  pipe = asyncio.subprocess.PIPE
  running = []

  async def start(*command, env, cwd):
    running.append(await asyncio.create_subprocess_exec(*command, env=env, cwd=cwd, stdin=pipe, stdout=pipe))
    return running[-1]

  with tempfile.TemporaryDirectory() as work:
    Path(work, "params/d").mkdir(parents=True)
    Path(work, "data").mkdir()
    try:
      web = await start(host, env=clean, cwd=work)
      base = (await web.stdout.readline()).decode().strip()
      source = await start(publisher, env=queues, cwd=work)
      # The receiver alone ignores late notifications, as the supervisor sees to.
      ignore = ["bash", "-c", 'trap "" USR2; exec "$@"', "collector"]
      reader = await start(*ignore, collector, "--feeds", env=queues, cwd=work)
      assert await reader.stdout.readline() == b"ready\n"

      async def publish(service, event=b""):
        source.stdin.write(record(service, event))
        return (await source.stdout.readexactly(1))[0]

      async def readers(service, count):
        async with asyncio.timeout(10):
          while await publish(service) != count:
            await asyncio.sleep(0.02)

      async with aiohttp.ClientSession(base) as session:
        async with session.get("/api/v1/data/services") as response:
          rates = {item["name"]: item["max_hz"] for item in await response.json()}
        listed = list(rates)
        assert set(listed) == set(DEFAULT_RAW_SERVICES) | set(SERVICE_SCHEMAS) | set(NEW)
        for service in set(listed) - set(NEW):
          assert rates[service] == 1000 // round(compact_service_interval(service) * 1000), service
        for service in listed:
          assert await publish(service) == 0, service  # Nobody asked, so nobody reads.
        compact = ",".join(SERVICE_SCHEMAS)
        every = ",".join(listed)
        first, second = [await session.ws_connect(f"/ws/compact_state?services={compact}") for _ in range(2)]
        multiplex = await session.ws_connect(f"/ws/raw_multiplex?services={every}")
        data = await session.ws_connect(f"/api/v1/data?services={every}&format=json")
        single = await session.ws_connect("/ws/raw/carState")
        for socket in (first, second):
          assert await socket.receive_json() == {"mode": "carrot-state-v1", "services": list(SERVICE_SCHEMAS)}
        assert await multiplex.receive_json() == build_raw_multiplex_hello(services=listed)
        assert await single.receive_json() == build_raw_hello(service="carState")
        assert (await data.receive_json())["services"] == listed
        for service in listed:
          await readers(service, 1)
        for turn in range(1, 6):
          sent = {}
          for service in listed:
            while True:
              event = message(service)
              if service not in SERVICE_SCHEMAS or expected(service, event, turn):
                break
            sent[service] = event
            await publish(service, event)
          for socket in (first, second):
            frames = {}
            while len(frames) < len(SERVICE_SCHEMAS):
              batch = await socket.receive_bytes(timeout=5)
              count, at, parts = struct.unpack_from("<H", batch, 4)[0], 6, []
              for _ in range(count):
                size = struct.unpack_from("<I", batch, at)[0]
                parts.append(batch[at + 4:at + 4 + size])
                at += 4 + size
              assert batch == encode_carrot_state_batch(parts)
              frames.update({part[4]: part for part in parts})
            for service, (place, _) in SERVICE_SCHEMAS.items():
              assert frames[place] == expected(service, sent[service], turn), service
          got = [await multiplex.receive_bytes(timeout=5) for _ in listed]
          assert sorted(got) == sorted(encode_raw_multiplex_frame(service=name, payload=event) for name, event in sent.items())
          assert await single.receive_bytes(timeout=5) == sent["carState"]
          texts = [await data.receive_json(timeout=5) for _ in listed]
          assert {text["service"] for text in texts} == set(listed)
        for socket in (first, second, multiplex, data, single):
          await socket.close()
        for service in listed:
          await readers(service, 0)

        # The web's own readings come from another process, on the same queues.
        own = await start(*ignore, collector, env=queues, cwd=work)
        assert await own.stdout.readline() == b"ready\n"
        await readers("carState", 1)
        single = await session.ws_connect("/ws/raw/carState")
        await readers("carState", 2)
        await single.close()
        await readers("carState", 1)
        own.stdin.close()
        assert await asyncio.wait_for(own.wait(), 5) == 0

        camera = await session.ws_connect("/ws/camera/road")
        assert await camera.receive_json() == {"type": "hello", "camera": "road", "mode": "direct-encode-relay"}
        await publish("roadEncodeData")
        await readers("roadEncodeData", 1)
        old, clock = CameraWsHub(None), "ts"
        for frame_id in range(1, 31):
          event = picture("roadEncodeData", frame_id, frame_id % 10 == 1)
          await publish("roadEncodeData", event)
          packet = await camera.receive_bytes(timeout=5)
          with log.Event.from_bytes(event) as parsed:
            frame = parsed.roadEncodeData
            want = old._pack_frame("road", frame, old._build_frame_sample(frame))
          sizes = [struct.unpack_from(">I", item)[0] for item in (packet, want)]
          metas = [json.loads(item[4:4 + size]) for item, size in zip((packet, want), sizes, strict=True)]
          assert [list(meta) for meta in metas] == [list(metas[1])] * 2
          assert abs(metas[0].pop(clock) - metas[1].pop(clock)) < 5
          assert metas[0] == metas[1]
          assert packet[4 + sizes[0]:] == want[4 + sizes[1]:]
        await camera.close()
        await readers("roadEncodeData", 0)
      reader.stdin.close()
      assert await asyncio.wait_for(reader.wait(), 5) == 0
      print(f"{len(listed)} services and the road camera reach several programs, and leave no reader")
    finally:
      for process in reversed(running):
        if process.returncode is None:
          process.send_signal(signal.SIGTERM)
          await process.wait()


if __name__ == "__main__":
  forms, *programs = [os.path.abspath(path) for path in sys.argv[1:]]
  encoders(forms)
  if programs:
    asyncio.run(whole_way(*programs))
