"""Load this checkout's server overlay without installing the Jetson runtime."""
from pathlib import Path
import sys
from types import ModuleType, SimpleNamespace as NS

import pytest


class ArtifactInvalid(Exception):
  pass


# The server overlay lives one level below the shared protocol, transport
# and ONNX helpers. Prefer these files even with a host install on sys.path.
root = Path(__file__).resolve().parents[2]
vendor = root / 'third_party/jetlink'
with pytest.MonkeyPatch.context() as change:
  change.syspath_prepend(str(root))
  for name in list(sys.modules):
    if name.startswith('jetlink.'):
      change.delitem(sys.modules, name)
  package = ModuleType('jetlink')
  package.__path__ = [str(vendor / 'jetlink'), str(vendor)]
  change.setitem(sys.modules, 'jetlink', package)
  # The tests supply their own backend, cache directory and telemetry.
  change.setitem(sys.modules, 'jetlink.server.backends.base', NS(Backend=object, ArtifactInvalid=ArtifactInvalid))
  change.setitem(sys.modules, 'jetlink.server.platform', NS(default_cache_dir=None))
  change.setitem(sys.modules, 'jetlink.server.telemetry', NS(CachedTelemetry=None, NoTelemetry=None))
  try:
    from jetlink.server import session as session
  finally:
    for name in list(sys.modules):
      if name.startswith('jetlink.'):
        del sys.modules[name]
