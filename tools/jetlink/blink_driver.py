"""Prepare optional USB CAN access at startup, never in an inference session."""
import hashlib
import json
import os
import shutil
import stat
import time
from pathlib import Path
import platform
import subprocess
import sys
import tempfile

ROOT = Path(__file__).parent
CANABLE_RULE = ''.join('SUBSYSTEM=="tty", ATTRS{idVendor}=="'+vid+'", ATTRS{idProduct}=="'+pid+'", GROUP="plugdev", MODE="0660"\n'
                       for vid, pid in (('16d0', '117e'), ('ad50', '60c4')))


def prepare_canable():
  # Protected Jetson images rebuild /etc on boot. Reinstall this narrow rule
  # before discovery so both cold-plug and later hot-plug use the service group.
  rule = Path('/etc/udev/rules.d/71-carrot-canable.rules')
  if not rule.exists() or rule.read_text() != CANABLE_RULE:
    with tempfile.TemporaryDirectory(prefix='carrot-canable-') as work:
      source = Path(work)/rule.name
      source.write_text(CANABLE_RULE)
      subprocess.run(['sudo', '-n', 'install', '-m', '0644', str(source), str(rule)], check=True, timeout=5)
    subprocess.run(['sudo', '-n', 'udevadm', 'control', '--reload-rules'], check=True, timeout=5)
    subprocess.run(['sudo', '-n', 'udevadm', 'trigger', '--subsystem-match=tty'], check=True, timeout=5)


# R36.4.7 SD image. The unprivileged cache is not a trust root. Accept only
# the exact reproducible bytes pinned by this signed release, never its path.
PEAK_DIGEST = 'b3ba1f1a38a1071e6b8ea0f2f3dc2310e874697fe20d007eedb7295adbeed7e4'
PEAK_CACHE = Path('/opt/carrot-jetlink/cache/peak_usb.ko')


def cache_supported(source, headers):
  try:
    return (platform.version() == '#1 SMP PREEMPT Thu Sep 18 15:08:33 PDT 2025' and
            platform.machine() == 'aarch64' and
            all(hashlib.sha256(path.read_bytes()).hexdigest() == digest for path, digest in (
              (source/'sources.json', '1af3be798638c3f036f45ab95ebe97b7ee8719aec8e58663edf8092bc832e545'),
              (headers/'.config', '60c4cba46aedc80fdcd5b4f2be980f51ab22ae43583f103637b05b75fe7008ed'),
              (headers/'Module.symvers', 'ae365d7d6e3f08376018cc71d62db2ebe18b6b2c08724086c8b7b3bba9252bf1'))))
  except OSError:
    return False


def restore_module(module):
  try:
    with open(PEAK_CACHE, 'rb', opener=lambda path, flags: os.open(path, flags | os.O_NOFOLLOW | os.O_NONBLOCK)) as stream:
      if not stat.S_ISREG(os.fstat(stream.fileno()).st_mode):
        return False
      data = stream.read(128 << 10)
    if hashlib.sha256(data).hexdigest() != PEAK_DIGEST:
      return False
    module.write_bytes(data)
    return True
  except OSError:
    return False


def remember_module(module):
  # Strip a separate copy. A missing tool or an unfamiliar build still leaves
  # the locally built module and current boot fully functional.
  try:
    copy = module.with_suffix('.stripped')
    shutil.copyfile(module, copy)
    subprocess.run(['strip', '--strip-debug', '--remove-section=.note.gnu.build-id', str(copy)], check=True, timeout=5)
    data = copy.read_bytes()
    if hashlib.sha256(data).hexdigest() == PEAK_DIGEST:
      with tempfile.TemporaryDirectory(dir=PEAK_CACHE.parent) as tmp:
        staged = Path(tmp)/'module'
        staged.write_bytes(data)
        staged.replace(PEAK_CACHE)
  except (OSError, subprocess.SubprocessError):
    pass


def insert_module(module):
  vermagic = subprocess.check_output(['modinfo','-F','vermagic',str(module)], text=True, timeout=5).split()
  if not vermagic or vermagic[0] != platform.release():
    raise ValueError('PEAK module kernel mismatch')
  subprocess.run(['sudo','-n','modprobe','can_dev'], check=True, timeout=5)
  subprocess.run(['sudo','-n','insmod',str(module)], check=True, timeout=5)


def prepare():
  profile = ROOT/'blinker_profile.json'
  if not profile.is_file():
    return False
  config = json.loads(profile.read_text())
  if config.get('enabled') is not True or config.get('driver_kernel') != platform.release():
    return False
  prepare_canable()
  if Path('/sys/module/peak_usb').is_dir():
    return True
  headers = Path('/lib/modules')/platform.release()/'build'
  if not headers.is_dir():
    raise RuntimeError('PEAK driver requires matching installed kernel headers')
  source = ROOT/'peak_usb'
  manifest = json.loads((source/'sources.json').read_text())
  with tempfile.TemporaryDirectory(prefix='carrot-peak-') as work:
    for name, item in manifest.items():
      if Path(name).name != name:
        raise ValueError('Invalid driver source name')
      data = (source/name).read_bytes()
      if hashlib.sha256(data).hexdigest() != item['sha256']:
        raise ValueError('PEAK source hash mismatch')
      (Path(work)/name).write_bytes(data)
    module = Path(work)/'peak_usb.ko'
    fast = cache_supported(source, headers)
    start = time.monotonic()
    if fast and restore_module(module):
      try:
        insert_module(module)
        print(f'jetlink_boot peak=hit seconds={time.monotonic()-start:.3f}', flush=True)
        return Path('/sys/module/peak_usb').is_dir()
      except (OSError, ValueError, subprocess.SubprocessError):
        if Path('/sys/module/peak_usb').is_dir():
          return True
        module.unlink(missing_ok=True)
    flags = ['KCFLAGS=-ffile-prefix-map='+work+'=.'] if fast else []
    subprocess.run(['nice','-n','10','make','-s','-C',str(headers),'M='+work, *flags,
                    'CONFIG_CAN_PEAK_USB=m','-j1','modules'], check=True, timeout=120,
                   stdout=subprocess.DEVNULL)
    insert_module(module)
    if fast:
      remember_module(module)
    print(f'jetlink_boot peak=build seconds={time.monotonic()-start:.3f}', flush=True)
  return Path('/sys/module/peak_usb').is_dir()


def prepare_optional():
  try:
    return prepare()
  except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as exc:
    print('Optional USB CAN preparation failed: '+str(exc), file=sys.stderr, flush=True)
    return False


if __name__ == '__main__':
  raise SystemExit(0 if prepare_optional() else 1)
