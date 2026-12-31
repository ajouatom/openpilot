"""Next-boot selection only. Never load the external catalog or start an engine."""
import json
import sys

from openpilot.common import big_model_catalog as catalog


def selection(requested=None, expected=None):
  with catalog.library_lock():
    pending = catalog.internal_id(pending=True)
    if requested is not None:
      if requested not in catalog.INTERNAL or expected != pending:
        raise ValueError("Invalid or stale model choice. Reopen the menu.")
      path = catalog.storage() / "internal-selection.json"
      # select_internal also takes the file lock. Keep the compare and write in this one lock.
      catalog.atomic_json(path, {"selected": requested})
      if catalog.read_json(path).get("selected") != requested:
        raise ValueError("Could not verify the saved model. Check before rebooting.")
      pending = requested
    boot = catalog.read_json(catalog.storage() / "boot-selection.json")
    current = boot.get("internal") if boot.get("boot") == catalog.boot_id() else None
    return {"ok": True, "options": catalog.INTERNAL, "current": current if isinstance(current, str) and current in catalog.INTERNAL else None,
            "selected": pending}


if __name__ == "__main__":
  try:
    if len(sys.argv) == 1:
      print(json.dumps(selection()))
    elif len(sys.argv) == 3:
      print("Saved for next boot:", selection(*sys.argv[1:])["selected"])
    else:
      sys.exit("Expected a model and the previous choice.")
  except (OSError, ValueError) as exc:
    sys.exit(str(exc))
