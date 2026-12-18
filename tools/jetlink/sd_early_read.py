# JetLink SD early read v1. Keep this process separate from update and inference.
if __name__ == '__main__':
  import sys
  if sys.argv[1:] == ['--read-cache-only']:
    """One-shot, read-only SD cache warmup. The server retains its own approval and engine selection."""
    import json
    import os
    import re
    import stat
    import time
    from pathlib import Path

    ROOT = Path('/opt/carrot-jetlink')
    CACHE = ROOT / 'cache'
    DATA = os.makedev(179, 17)
    OPT = os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK | os.O_CLOEXEC


    def metadata(path, limit):
        with os.fdopen(os.open(path, OPT), 'rb', buffering=0) as stream:
            st = os.fstat(stream.fileno())
            if not stat.S_ISREG(st.st_mode) or not 0 < st.st_size <= limit:
                raise ValueError('metadata')
            data = json.loads(stream.read(limit + 1))
            if not isinstance(data, dict):
                raise ValueError('metadata')
            return data


    def candidate():
        if os.getuid() != 1000 or metadata('/run/carrot-storage.json', 4096).get('state') != 'protected':
            return
        if not Path('/sys/class/block/mmcblk0p1/ro').read_text().strip() == '1':
            return
        for folder in (ROOT, CACHE, CACHE / 'engines'):
            st = folder.lstat()
            if st.st_dev != DATA or not stat.S_ISDIR(st.st_mode):
                return
        pin = metadata(ROOT / 'current/openpilot/selfdrive/modeld/jetlink/jetson_model.json', 16384)
        last = metadata(CACHE / 'last-loaded.json', 4096)
        sha = pin['sha256']
        if not re.fullmatch('[a-f0-9]{64}', sha) or last['sha256'] != sha or last['backend'] != 'trt':
            return
        files = list((CACHE / 'engines').glob(sha[:16] + '.trt*.Orin-sm87.plan'))
        if len(files) != 1 or not re.fullmatch(r'[a-f0-9]{16}\.trt[0-9.]+\.Orin-sm87\.plan', files[0].name):
            return
        if metadata(files[0].with_suffix('.json'), 65536)['spec']['sha256'] != sha:
            return
        return files[0]


    def main():
        path = candidate()
        if path is None:
            print('early_plan skip')
            return
        with os.fdopen(os.open(path, OPT), 'rb', buffering=0) as stream:
            st = os.fstat(stream.fileno())
            if st.st_dev != DATA or not stat.S_ISREG(st.st_mode) or not 0 < st.st_size <= 1024 ** 3:
                return
            started = time.monotonic()
            print(f'early_plan start={started:.6f} size={st.st_size}', flush=True)
            buf = bytearray(1024 * 1024)
            count = 0
            while count < st.st_size and time.monotonic() - started < 18:
                n = stream.readinto(buf)
                if not n:
                    break
                count += n
            end = time.monotonic()
            print(f'early_plan end={end:.6f} bytes={count} seconds={end-started:.6f}', flush=True)


    try:
        import signal
        signal.alarm(22)
        os.nice(10)
        main()
    except (OSError, TypeError, KeyError, ValueError, MemoryError) as exc:
        print('early_plan skip', type(exc).__name__)
    raise SystemExit(0)

  if sys.argv[1:] == ['activate']:
    def schedule_sd_read():
      import json, os, subprocess
      from pathlib import Path
      root = Path('/opt/carrot-jetlink')
      script = root / 'updater/update_host.py'
      if (os.geteuid() != 0 or Path(__file__).resolve() != script or
          not (root / 'boot-update-required').is_file() or
          any((root / 'updates' / name).exists() for name in ('pending.json', 'transaction.json')) or
          root.stat().st_dev != os.makedev(179, 17) or
          Path('/sys/class/block/mmcblk0p1/ro').read_text().strip() != '1' or
          b'nvidia,p3768-0000+p3767-0005-super' not in Path('/proc/device-tree/compatible').read_bytes().split(b'\0') or
          Path('/sys/class/dmi/id/bios_version').read_text().strip() != '36.4.7-gcid-42132812' or
          'carrot.sdrcm' in Path('/proc/cmdline').read_text()):
        return
      storage = json.loads(Path('/run/carrot-storage.json').read_text())
      if storage.get('state') != 'protected' or storage.get('system_read_only') is not True:
        return
      # The activation unit remains active after exit. Start the reader with
      # no supplementary groups and no dependency on the early system bus.
      subprocess.Popen(['/usr/bin/python3', '-I', '-B', '-S', str(script), '--read-cache-only'],
                       stdin=subprocess.DEVNULL, user=1000, group=1000, extra_groups=[],
                       start_new_session=True)
    try:
      schedule_sd_read()
    except Exception as error:
      print('early_plan unavailable', type(error).__name__, flush=True)
