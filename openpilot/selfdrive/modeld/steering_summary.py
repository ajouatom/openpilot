"""Build an allowlisted, pooled summary. No per-drive records or identifiers leave this module."""

import json
import os
from pathlib import Path
import stat

from tools.jetlink.study.score import merge_summaries


def export_summary(root: Path):
  if not root.exists():
    return None
  info = root.lstat()
  if not stat.S_ISDIR(info.st_mode) or info.st_uid != os.getuid() or info.st_mode & 0o077:
    raise ValueError('Invalid summary directory')
  files = sorted(root.glob('summary-*.json'), key=lambda p: p.lstat().st_mtime_ns, reverse=True)[:8]
  if not files:
    return None
  docs = []
  for path in files:
    with os.fdopen(os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK), 'rb') as fp:
      info = os.fstat(fp.fileno())
      if (
        not stat.S_ISREG(info.st_mode)
        or info.st_uid != os.getuid()
        or info.st_mode & 0o077
        or info.st_nlink != 1
        or not 0 < info.st_size <= 16384
      ):
        raise ValueError('Invalid summary file')
      docs.append(json.loads(fp.read(16384)))
  return merge_summaries(docs)
