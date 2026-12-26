import os
from pathlib import Path
import re
import shlex
import subprocess
import sys


def test_can_tx_stall_ioniq5(tmp_path):
  root = Path(__file__).resolve().parents[2]
  driver = (root / "panda/board/drivers/fdcan.h").read_text(encoding="utf-8")
  process_can = re.search(r"^void process_can\(.*?^}\n", driver, re.M | re.S).group(0)
  # a host address does not fit the 32 bits of the MCU's
  (tmp_path / "process_can.inc").write_text(process_can.replace("uint32_t TxFIFOSA", "uintptr_t TxFIFOSA"), encoding="utf-8")
  binary = tmp_path / ("stall.exe" if sys.platform == "win32" else "stall")
  subprocess.run([*shlex.split(os.environ.get("CC", "cc")), "-O2", "-UNDEBUG", f"-I{tmp_path}", f"-I{root / 'panda/board'}", f"-I{root / 'panda'}",
                  f"-I{root / 'opendbc_repo/opendbc/safety'}", str(Path(__file__).with_name("can_tx_stall_ioniq5.c")), "-o", str(binary)], check=True)
  subprocess.run([str(binary)], check=True, timeout=30)


if __name__ == "__main__":
  import tempfile
  with tempfile.TemporaryDirectory() as directory:
    test_can_tx_stall_ioniq5(Path(directory))
