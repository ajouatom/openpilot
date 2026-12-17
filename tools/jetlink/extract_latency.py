"""Extract only numeric Jetlink timings from C4 rlog.zst files to stdout."""
import argparse
import json
from pathlib import Path
import sys

if __package__:
  from .compare_latency import c4_context, C4, COUNTERS
else:
  from compare_latency import c4_context, C4, COUNTERS


def sample(line):
  try:
    data = c4_context(json.loads(line))
    if not all(type(data[k]) is int for k in ('frame_id', 'wire_seq')):
      return None
    fields = {k: data[k] for k in ('frame_id', 'wire_seq', 'aux_messages', 'aux_dispatch_us')
              if type(data.get(k)) is int}
    usb = data['usb']
    fields['usb'] = {k: usb[k] for k in C4 + COUNTERS + ('write_first_done_ns', 'write_last_submit_ns',
                     'read_first_submit_ns', 'owner_receive_ns', 'owner_response_ns') if type(usb.get(k)) is int}
    return fields
  except (KeyError, TypeError, ValueError, AttributeError):
    return None


if __name__ == '__main__':
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('rlogs', type=Path, nargs='+')
  args = parser.parse_args()
  root = Path(__file__).resolve().parents[2]
  sys.path.insert(0, str(root / 'tools/nx4_turn_replay'))
  import extract
  extract.activate_schema(root)
  count = 0
  for path in args.rlogs:
    for event in extract.events(path):
      name = event.which()
      if name in ('logMessage', 'errorLogMessage'):
        data = sample(getattr(event, name))
        if data:
          count += 1
          print(json.dumps(data))
  print(f'{count} Jetlink timing records', file=sys.stderr)
