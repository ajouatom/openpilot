"""Only persist steering research totals from a consenting device. No control publisher."""

from tools.jetlink.study.score import document
import json
import os
from pathlib import Path
import shutil
import tempfile


ROOT = Path('/data/carrot-research-h427-phases')
SERVICES = ('modelV2', 'carState', 'controlsState', 'carControl')


def opted_in(params):
  try:
    return params.get_bool('CarrotResearchMode') is True and not params.get_bool('DisableLogging')
  except Exception:
    return False


def collecting(params):
  try:
    return opted_in(params) and params.get_int('CarrotCruiseMode') in (1, 2, 3)
  except Exception:
    return False


def save(rows, params, current=None, root=ROOT):
  if not opted_in(params) or not any(row[0] for row in rows):
    return current
  root.mkdir(mode=0o700, exist_ok=True)
  if (
    root.is_symlink()
    or root.stat().st_mode & 0o077
    or root.stat().st_uid != os.getuid()
    or shutil.disk_usage(root).free < 1 << 30
  ):
    return current
  payload = json.dumps(document(rows), allow_nan=False).encode()
  if len(payload) > 16384:
    return current
  with tempfile.NamedTemporaryFile(dir=root, prefix='.write-', delete=False) as fp:
    tmp = Path(fp.name)
    try:
      fp.write(payload)
      fp.close()
      if not opted_in(params):
        return current
      target = current or root / ('summary-' + os.urandom(8).hex() + '.json')
      tmp.replace(target)
    finally:
      tmp.unlink(missing_ok=True)
  for old in sorted(root.glob('summary-*.json'), key=lambda p: p.stat().st_mtime_ns, reverse=True)[8:]:
    old.unlink()
  return target
