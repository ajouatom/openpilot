import os
from pathlib import Path
import shlex
import subprocess
import sys


def test_can_tx_queue(tmp_path):
  root = Path(__file__).resolve().parents[2]
  binary = tmp_path / ("tx.exe" if sys.platform == "win32" else "tx")
  compiler = shlex.split(os.environ.get("CC", "cc"))
  for flags in (["-DTEST_CLASSIC"], []):
    subprocess.run([*compiler, *flags, "-O2", "-UNDEBUG", f"-I{root / 'panda/board'}", f"-I{root / 'panda'}",
                    f"-I{root / 'opendbc_repo/opendbc/safety'}", str(Path(__file__).with_name("can_tx_queue.c")), "-o", str(binary)], check=True)
    log = subprocess.check_output([str(binary)], text=True, timeout=10)
    assert "txq bus=0 q=0 peak=3 us=100000 id=832 hw_us=0 hw_id=0 drop=2" in log
    if not flags:
      assert "txq bfwd_id=298 q=0" in log and "expired=2" in log
