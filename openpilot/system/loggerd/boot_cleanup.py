"""Release abandoned loggerd markers before the first recording of a boot."""
import os
import re
from pathlib import Path


SEGMENT = re.compile(r'(?:[0-9a-f]{8}--[0-9a-f]{10}|[0-9]{4}-[0-9]{2}-[0-9]{2}--[0-9]{2}-[0-9]{2}-[0-9]{2})--[0-9]+')
RECORDING_LOCKS = {'rlog.lock', 'fcamera.hevc.lock', 'ecamera.hevc.lock', 'dcamera.hevc.lock', 'qcamera.ts.lock'}


def clear_recording_locks(root: str, shm: str) -> int:
  # /dev/shm survives manager restarts, but not a device reboot. Never infer
  # whether a writer is active from the wall clock or the last route number.
  try:
    (Path(shm) / '.carrot_recording_locks_checked').touch(exist_ok=False)
  except FileExistsError:
    return 0

  cleared = 0
  if not os.path.isdir(root) or os.path.islink(root):
    return 0
  with os.scandir(root) as segments:
    for segment in segments:
      try:
        if not SEGMENT.fullmatch(segment.name) or not segment.is_dir(follow_symlinks=False):
          continue
        with os.scandir(segment.path) as files:
          for entry in files:
            if entry.name in RECORDING_LOCKS and entry.is_file(follow_symlinks=False):
              os.unlink(entry.path)
              cleared += 1
      except OSError as exc:
        print(f"Could not clear recording locks in {segment.name}: {exc}")
  return cleared
