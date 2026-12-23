"""Manager entry for the native Carrot Web service."""
import os
from pathlib import Path


def main():
  repo = Path(__file__).resolve().parents[3]
  # Keep the module name visible to restart.sh after replacing this process.
  os.execvp("bash", ["bash", str(repo / "scripts/carrot_web_watchdog.sh"), str(repo), "manager",
                     "openpilot.selfdrive.carrot.carrot_server"])


if __name__ == "__main__":
  main()
