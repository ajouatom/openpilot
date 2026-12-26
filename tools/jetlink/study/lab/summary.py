"""Only persist paired trial totals from a consenting device. No control publisher."""

from tools.jetlink.study.lab.score import document
import json
import os
from pathlib import Path
import shutil
import tempfile


ROOT = Path('/data/carrot-research-owner-route4212')
SERVICES = ('modelV2', 'carState', 'controlsState', 'carControl')


def opted_in(params):
  try:
    from openpilot.common.big_model_catalog import lab_consent
    from openpilot.selfdrive.modeld.steering_research import collecting
    return collecting(params) and lab_consent()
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
  summary = document(rows)
  summary['schema'] = 'owner-steer4212-path-v1'
  summary['observer_commit'] = 'af8ad4498a2e18d6a20f41d3c9fd405d19ddb39f'
  payload = json.dumps(summary, allow_nan=False).encode()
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
