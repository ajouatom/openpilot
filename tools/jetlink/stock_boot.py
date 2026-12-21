"""One-time stock Orin SD tuning. No slot, capsule, mount, or boot-order changes."""
import ctypes
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import time

ROOT = Path('/opt/carrot-jetlink')
BACKUP = ROOT / 'updates/stock-boot-v1'
EXT = Path('/boot/extlinux/extlinux.conf')
EFI = '/usr/bin/efibootmgr'
BIOS = '36.4.7-gcid-42132812'
REV = Path(__file__).resolve().parents[2]
LIBS = []


def supported(root=Path('/')):
  try:
    data = root / 'opt/carrot-jetlink'
    boot = (root / 'proc/sys/kernel/random/boot_id').read_text().strip()
    cmd = (root / 'proc/cmdline').read_text().split()
    gate = json.loads((root / 'run/carrot-jetlink-boot-ready.json').read_bytes())
    fw = root / 'sys/firmware/efi/efivars'
    if not fw.is_dir() or any(next(fw.glob(name+'-*'), None) for name in ('BootNext', 'BootChainFwNext', 'BootChainFwStatus')):
      return False
    if any((data/'updates'/name).exists() for name in ('pending.json', 'transaction.json', 'disable-stock-boot')):
      return False
    if b'--read-cache-only' in (data/'updater/update_host.py').read_bytes():
      return False  # locally customized owner updater
    if (root / 'etc/carrot-jetlink-protected.json').exists():
      storage = json.loads((root / 'run/carrot-storage.json').read_bytes())
      if storage.get('state') != 'protected' or storage.get('system_read_only') is not True:
        return False
    return (bool(boot) and gate.get('boot_id') == boot and
            gate.get('source_commit') == (data/'current/SOURCE_COMMIT').read_text().strip() and
            (data/'boot-update-required').is_file() and
            (root/'sys/class/dmi/id/bios_version').read_text().strip() == BIOS and
            b'nvidia,p3768-0000+p3767-0005-super' in (root/'proc/device-tree/compatible').read_bytes().split(b'\0') and
            [v for v in cmd if v.startswith('root=')] == ['root=/dev/mmcblk0p1'] and
            not any(v.startswith(('carrot.', 'init=', 'rdinit=')) for v in cmd))
  except (OSError, ValueError, TypeError, AttributeError):
    return False


def menu(data):
  """Keep alternate entries, existing short waits and all other kernel arguments."""
  lines = data.decode('utf8').splitlines(keepends=True)
  labels = []
  defaults = []
  timeouts = []
  for i, line in enumerate(lines):
    fields = line.split()
    if not fields or fields[0].startswith('#'):
      continue
    key = fields[0].upper()
    if key in ('INCLUDE', 'CONFIG'):
      raise ValueError('Indirect extlinux layout')
    if key in ('LABEL', 'DEFAULT', 'TIMEOUT'):
      if len(fields) != 2:
        raise ValueError('Ambiguous extlinux entry')
      if key == 'LABEL':
        labels.append((i, fields[1]))
      elif key == 'DEFAULT':
        defaults.append(fields[1])
      else:
        timeouts.append(i)
  if not labels or len(defaults) > 1 or len(timeouts) > 1:
    raise ValueError('Ambiguous boot menu')
  active = defaults[0] if defaults else labels[0][1]
  matches = [i for i, (_, label) in enumerate(labels) if label == active]
  if len(matches) != 1:
    raise ValueError('Default boot entry not unique')
  n = matches[0]
  end = labels[n+1][0] if n+1 < len(labels) else len(lines)
  args = [i for i in range(labels[n][0]+1, end) if re.match(r'^\s*APPEND\s+', lines[i], re.I)]
  if len(args) != 1:
    raise ValueError('Expected one kernel command line')
  idx = args[0]
  words = lines[idx].split()
  if ([v for v in words if v.startswith('root=')] != ['root=/dev/mmcblk0p1'] or
      any(v in words for v in ('--', 'debug', 'ignore_loglevel')) or '#' in lines[idx] or '\\' in lines[idx]):
    raise ValueError('Custom kernel arguments')
  if 'quiet' not in words:
    line = lines[idx].rstrip('\r\n')
    lines[idx] = line + ' quiet' + lines[idx][len(line):]
  if timeouts:
    i = timeouts[0]
    if lines[i].split()[1] == '30':
      lines[i] = re.sub(r'30(?=\s*$)', '10', lines[i])
  return ''.join(lines).encode('utf8')


def store(path, raw, mode=0o600):
  with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as f:
    tmp = Path(f.name)
    try:
      f.write(raw)
      f.flush()
      os.fchmod(f.fileno(), mode)
      os.fsync(f.fileno())
      f.close()
      os.replace(tmp, path)
      fd = os.open(path.parent, os.O_DIRECTORY | os.O_RDONLY)
      try:
        os.fsync(fd)
      finally:
        os.close(fd)
    finally:
      tmp.unlink(missing_ok=True)


def timeout():
  output = subprocess.check_output([EFI], text=True, timeout=4, env={'LC_ALL': 'C'}, errors='replace')
  values = re.findall(r'^Timeout:\s*(\d+)\s+seconds?\s*$', output, re.M)
  return int(values[0]) if len(values) == 1 and 'BootNext:' not in output else None


def change_timeout(value):
  subprocess.run([EFI, '-t', str(value)], check=True, stdout=subprocess.DEVNULL, timeout=5)
  if timeout() != value:
    raise ValueError('UEFI wait verification failed')


def configure_wait(folder, restore):
  mark = folder/'timeout-before'
  if restore:
    if mark.exists() and mark.read_bytes() == b'5' and timeout() == 1:
      change_timeout(5)
      return 'restored'
    return 'unchanged'
  if mark.exists():
    return 'already attempted'
  old = timeout()
  if old != 5:
    return f'kept {old}'
  store(mark, b'5')
  change_timeout(1)
  return '5s to 1s'


def configure_menu(folder, restore, path=EXT):
  saved = folder/'extlinux.before'
  if path.is_symlink() or not path.is_file() or path.stat().st_size > 131072:
    return 'unknown layout'
  raw = path.read_bytes()
  if restore:
    if not saved.exists() or raw != menu(saved.read_bytes()):
      return 'unchanged'
    proposed = saved.read_bytes()
  else:
    if saved.exists():
      return 'already attempted'
    proposed = menu(raw)
  if raw == proposed:
    return 'already configured'
  if os.statvfs(path).f_flag & os.ST_RDONLY:
    return 'read-only; no remount'
  if not restore:
    store(saved, raw)
  if path.read_bytes() != raw:
    raise ValueError('Boot configuration changed')
  mode = path.stat().st_mode & 0o777
  store(path, proposed, mode)
  if path.read_bytes() != proposed:
    store(path, raw, mode)
    raise ValueError('Boot configuration verification failed')
  return 'restored' if restore else 'updated'


def configure(restore=False):
  import fcntl
  if os.geteuid() != 0 or REV != (ROOT/'current').resolve() or not supported():
    return
  if BACKUP.is_symlink() or BACKUP.parent.is_symlink():
    return
  BACKUP.mkdir(mode=0o700, exist_ok=True)
  if BACKUP.stat().st_uid or BACKUP.stat().st_mode & 0o077:
    return
  with (BACKUP/'lock').open('a') as lock:
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    done = BACKUP/'result.json'
    if done.exists() and not restore:
      return
    result = {}
    for name, action in [('extlinux', configure_menu), ('uefi', configure_wait)]:
      try:
        result[name] = action(BACKUP, restore)
      except (OSError, ValueError, subprocess.SubprocessError) as e:
        result[name] = 'skipped: ' + type(e).__name__
    store(done, json.dumps(result).encode())
    print('stock_boot', result, flush=True)


def start():
  """Called from the signed server, after migration and USB approval."""
  import threading

  def prepare():
    try:
      if not supported() or REV != (ROOT/'current').resolve():
        return
      if not BACKUP.exists():
        helper = subprocess.Popen(['/usr/bin/sudo', '-n', '/usr/bin/python3', '-I', '-B', str(Path(__file__).resolve()), '--apply'],
                                  stdin=subprocess.DEVNULL)
        threading.Thread(target=helper.wait, daemon=True, name='sd-profile-wait').start()
      if not any(Path(p).is_char_device() for p in ('/dev/nvhost-ctrl-gpu', '/dev/nvgpu/igpu0/ctrl')):
        return
      # No engine selection or model execution here. Keep the primary context in this process.
      cuda = ctypes.CDLL('/usr/local/cuda/lib64/libcudart.so.12')
      LIBS.append(cuda)
      if cuda.cudaSetDevice(0) == 0 and cuda.cudaFree(ctypes.c_void_p()) == 0:
        print(f'jetlink_boot cuda_ready_at={time.monotonic():.3f}', flush=True)
        LIBS.append(ctypes.CDLL('libnvinfer.so.10', mode=os.RTLD_LAZY | os.RTLD_LOCAL))
    except (OSError, ValueError, AttributeError, RuntimeError, subprocess.SubprocessError) as e:
      print('stock_boot skip', type(e).__name__, flush=True)

  try:
    threading.Thread(target=prepare, name='stock-sd-boot', daemon=True).start()
  except RuntimeError:
    pass


if __name__ == '__main__' and sys.argv[1:] in (['--apply'], ['--restore']):
  configure(sys.argv[1] == '--restore')
