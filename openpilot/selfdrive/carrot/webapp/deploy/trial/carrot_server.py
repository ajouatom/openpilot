"""Trial manager entry. Importing this module must never start the listener."""
import os
from pathlib import Path
import sys


def main():
  if bootstrap := os.environ.get("CARROT_WEB_BOOTSTRAP"):
    os.chdir(os.environ["CARROT_WEB_TRIAL"])
    os.execv(bootstrap, [__name__, "trial", "manager"])

  binary = Path(os.environ["CARROT_WEB_TRIAL"]) / "current-7000" / "carrot-web"
  os.environ.setdefault("CARROT_SETTINGS_PATH", str(Path(__file__).absolute().parents[1] / "carrot_settings.json"))
  os.environ.setdefault("CARROT_WEB_CORES", "0,1,2")
  os.execv(binary, [__name__, *sys.argv[1:]])
