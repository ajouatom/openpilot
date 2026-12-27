"""One-time device upgrade, under the launcher's boot lock and before either UI starts."""
import os
from pathlib import Path


def migrate_display_modes(params, marker: Path) -> None:
  if marker.exists():
    return

  # Keep this outside Params and the checkout. Restoring a profile or running an
  # older branch that removes unknown Params must not re-arm the upgrade.
  marker.parent.mkdir(parents=True, exist_ok=True)
  for key in ("CarrotWebMode", "CarrotUiRenderer"):
    # Rewriting an existing 1 would clear the renderer's failure history.
    if params.get(key) != 1:
      params.put_int(key, 1)
      if params.get(key) != 1:
        raise OSError(f"Failed to save {key}")

  marker.touch(exist_ok=False)
  if os.name == "posix":
    fd = os.open(marker.parent, os.O_RDONLY)
    try:
      os.fsync(fd)
    finally:
      os.close(fd)


if __name__ == "__main__":
  import sys
  from openpilot.common.params import Params

  migrate_display_modes(Params(), Path(sys.argv[1]))
