"""Allocated space on the device data partition, shared by desktop and mobile."""
import os
import shutil
import stat
import threading
import time

from ...config import CARROT_DATA_DIR, DASHCAM_ROOT, SCREEN_RECORDING_DIRS

_lock = threading.Lock()
_expires = 0.
_sizes = {}


def _scan(root, folders):
  device = os.stat(root).st_dev
  sizes = dict.fromkeys((*folders, 'video'), 0)
  seen = set()
  for name, paths in folders.items():
    stack = list(paths)
    while stack:
      path = stack.pop()
      try:
        st = os.lstat(path)
        if st.st_dev != device or st.st_ino in seen or stat.S_ISLNK(st.st_mode):
          continue
        if st.st_nlink > 1 or stat.S_ISDIR(st.st_mode):
          seen.add(st.st_ino)
        if stat.S_ISDIR(st.st_mode):
          with os.scandir(path) as entries:
            stack.extend(entry.path for entry in entries)
        kind = 'video' if name == 'logs' and path.endswith(('.hevc', '.ts', '.mp4', '.mkv')) else name
        sizes[kind] += st.st_blocks * 512
      except FileNotFoundError:
        continue
  return sizes


def storage_usage():
  global _sizes, _expires
  with _lock:
    if time.monotonic() >= _expires:
      _sizes = _scan('/data', {'logs': [DASHCAM_ROOT], 'screen': SCREEN_RECORDING_DIRS,
                               'software': ['/data/openpilot'], 'carrot': [CARROT_DATA_DIR]})
      _expires = time.monotonic() + 60
    usage = shutil.disk_usage('/data')
    return {'free': usage.free, 'total': usage.total, 'sizes': _sizes}
