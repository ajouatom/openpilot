#!/usr/bin/python3
# Tests only: `openpilot-carrot-server --b1-controller LOCK` without a radio.
import asyncio
import fcntl
import json
import os
import sys

sys.path.insert(0, os.getcwd())
assert sys.argv.pop(1) == '--b1-controller'

HELD = 3


async def main(stdin, out):
  from openpilot.selfdrive.carrot.bluetooth.b1_monitor import Monitor
  from tools.carrot_b1 import auto_update

  monitor = Monitor()

  async def commands():
    # The host closes this pipe to stop, also when it is killed.
    reader = asyncio.StreamReader()
    await asyncio.get_running_loop().connect_read_pipe(lambda: asyncio.StreamReaderProtocol(reader), stdin)
    while line := await reader.readline():
      if line == b'discover\n':
        monitor.next_discovery = 0.

  async def report():
    previous = None
    while True:
      current = {'state': str(monitor.state)[:200], 'firmware': str(monitor.firmware_state)[:200]}
      if current != previous:
        out.write(json.dumps(current) + '\n')
        out.flush()
        previous = current
      await asyncio.sleep(.25)

  stop = asyncio.create_task(commands())
  tasks = [stop] + [asyncio.create_task(work) for work in (monitor.run(), auto_update.run(monitor), report())]
  done, pending = await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
  for task in pending:
    task.cancel()
  # Cancelling the controller releases the indicator lease and disconnects the board.
  await asyncio.gather(*pending, return_exceptions=True)
  for task in done:
    task.result()
  return 0 if stop in done else 1


# Libraries may print. Keep the report pipe for this script and use the host log instead.
output = os.fdopen(os.dup(1), 'w', encoding='utf-8')
os.dup2(2, 1)
os.makedirs(os.path.dirname(sys.argv[1]), mode=0o700, exist_ok=True)
lock = open(sys.argv[1], 'ab')
try:
  fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
except BlockingIOError:
  sys.exit(HELD)
sys.exit(asyncio.run(main(sys.stdin, output)))
