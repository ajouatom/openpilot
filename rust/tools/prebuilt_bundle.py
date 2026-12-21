"""Package the Cargo executables and the eGPU frame bridge; the checkout supplies assets and the update helper."""
import hashlib
import json
import re
import stat
import struct
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile, ZipInfo

MAX_BYTES = 2 << 30
_MANIFEST = 'manifest.json'
_BRIDGE = 'libcarrot_egpu.so'
_REQUIRED = {'openpilot-launch', 'openpilot-manager', 'openpilot-carrot-recovery', 'openpilot-agnos'}
_ELF = struct.Struct('<16sHHIQQQIHHHHHH')
_PHDR = struct.Struct('<IIQQQQQQ')


def binaries(root: Path) -> list[str]:
  args = json.loads((root / 'rust/ci/runtime/build-args.json').read_text(encoding='utf-8'))
  if not isinstance(args, list) or not all(isinstance(arg, str) for arg in args):
    raise ValueError('invalid runtime build arguments')
  names = []
  for i, arg in enumerate(args):
    if arg.startswith('--bin='):
      raise ValueError('expected a separate --bin argument')
    if arg == '--bin':
      name = args[i + 1] if i + 1 < len(args) else ''
      if not re.fullmatch(r'[a-zA-Z0-9_][a-zA-Z0-9_.+-]*', name) or name in (_MANIFEST, _BRIDGE) or name in names:
        raise ValueError(f'invalid or duplicate binary: {name!r}')
      names.append(name)
  if not _REQUIRED.issubset(names):
    raise ValueError('required runtime binaries missing')
  return [name for name in names if name != 'openpilot-runtime-install'] + [_BRIDGE]


def _identity(head, agnos):
  if not re.fullmatch(r'[0-9a-f]{40}', head) or not re.fullmatch(r'[a-zA-Z0-9_.-]+', agnos):
    raise ValueError('invalid commit or AGNOS version')
  return {'schema': 1, 'source_commit': head, 'agnos_version': agnos, 'architecture': 'aarch64'}


def _check_elf(file, size):
  bridge = Path(file.name).name == _BRIDGE
  file.seek(0)
  header = file.read(_ELF.size)
  if len(header) != _ELF.size:
    raise ValueError(f'truncated ELF header: {file.name}')
  ident, kind, machine, version, entry, phoff, shoff, _, ehsize, entsize, count, shsize, sections, _ = _ELF.unpack(header)
  valid_entry = (kind == 3 and entry == 0) if bridge else (entry != 0 and entry % 4 == 0)
  if (ident[:7] != b'\x7fELF\x02\x01\x01' or ident[7] not in (0, 3) or kind not in (2, 3) or
      machine != 183 or version != 1 or ehsize != _ELF.size or entsize != _PHDR.size or
      not valid_entry or not count or phoff < ehsize or phoff + count * entsize > size or
      (sections and (shoff < ehsize or shsize != 64 or shoff + sections * shsize > size))):
    raise ValueError(f'invalid AArch64 ELF: {file.name}')
  # Only the named cdylib may lack an entry point.
  file.seek(phoff)
  executable = dynamic = False
  for _ in range(count):
    segment, flags, offset, address, _, length, memory, _ = _PHDR.unpack(file.read(entsize))
    if bridge and segment == 3:  # PT_INTERP
      raise ValueError(f'unexpected interpreter: {file.name}')
    if bridge and segment == 2:  # PT_DYNAMIC
      if dynamic or length < 16 or length % 16 or length > memory or offset + length > size:
        raise ValueError(f'invalid ELF dynamic segment: {file.name}')
      dynamic = True
    if segment == 1:  # PT_LOAD
      if length > memory or offset + length > size:
        raise ValueError(f'invalid ELF load segment: {file.name}')
      if flags & 1 and (length >= 4 if bridge else address <= entry and entry + 4 <= address + length):
        executable = True
  if not executable or (bridge and not dynamic):
    raise ValueError(f'missing required ELF segments: {file.name}')
  file.seek(0)


def _copy(source, target, size):
  digest = hashlib.sha256()
  while block := source.read(1 << 20):
    size -= len(block)
    if size < 0:
      raise ValueError('binary larger than advertised')
    digest.update(block)
    target.write(block)
  if size:
    raise ValueError('truncated binary')
  return digest.hexdigest()


def pack(root: Path, source: Path, archive: Path, head: str, agnos: str):
  manifest = _identity(head, agnos)
  names = binaries(root)
  if not stat.S_ISDIR(source.lstat().st_mode):
    raise ValueError('expected a real release directory')
  files = {}
  total = 0
  for name in names:
    info = (source / name).lstat()
    total += info.st_size
    if (not stat.S_ISREG(info.st_mode) or not info.st_mode & 0o111 or
        info.st_size < _ELF.size or total > MAX_BYTES):
      raise ValueError(f'invalid binary or bundle too large: {name}')
    files[name] = {'size': info.st_size}

  with archive.open('xb') as output, ZipFile(output, 'w', compression=ZIP_DEFLATED) as bundle:
    for name in names:
      member = ZipInfo(name)
      member.external_attr = (stat.S_IFREG | 0o755) << 16
      member.compress_type = ZIP_DEFLATED
      member.file_size = files[name]['size']
      with (source / name).open('rb') as binary:
        _check_elf(binary, member.file_size)
        with bundle.open(member, 'w') as target:
          files[name]['sha256'] = _copy(binary, target, member.file_size)
    manifest['files'] = files
    bundle.writestr(ZipInfo(_MANIFEST), json.dumps(manifest, sort_keys=True), compress_type=ZIP_DEFLATED)


def _unique(items):
  result = dict(items)
  if len(result) != len(items):
    raise ValueError('duplicate manifest key')
  return result


def unpack(root: Path, archive: Path, dest: Path, head: str, agnos: str):
  expected = _identity(head, agnos)
  names = binaries(root)
  if not stat.S_ISDIR(dest.lstat().st_mode) or any(dest.iterdir()):
    raise ValueError('expected an empty staging directory')
  if not stat.S_ISREG(archive.lstat().st_mode):
    raise ValueError('expected a regular archive')
  with ZipFile(archive) as bundle:
    if len(bundle.infolist()) != len(names) + 1 or set(bundle.namelist()) != {*names, _MANIFEST}:
      raise ValueError('unexpected, missing or duplicate bundle member')
    for item in bundle.infolist():
      if (item.orig_filename != item.filename or item.compress_type != ZIP_DEFLATED or
          stat.S_IFMT(item.external_attr >> 16) not in (0, stat.S_IFREG) or item.external_attr & 0x10):
        raise ValueError(f'invalid bundle member: {item.filename!r}')
    if bundle.getinfo(_MANIFEST).file_size > 1 << 20 or sum(bundle.getinfo(n).file_size for n in names) > MAX_BYTES:
      raise ValueError('bundle too large')
    manifest = json.loads(bundle.read(_MANIFEST), object_pairs_hook=_unique)
    if not isinstance(manifest, dict):
      raise ValueError('invalid manifest')
    files = manifest.pop('files', None)
    if manifest != expected or type(manifest['schema']) is not int or not isinstance(files, dict) or set(files) != set(names):
      raise ValueError('runtime identity or binary list mismatch')
    for name in names:
      size = bundle.getinfo(name).file_size
      record = files[name]
      if (size < _ELF.size or not isinstance(record, dict) or set(record) != {'size', 'sha256'} or
          type(record['size']) is not int or record['size'] != size):
        raise ValueError(f'invalid manifest entry: {name}')
      with bundle.open(name) as source, (dest / name).open('x+b') as binary:
        if _copy(source, binary, size) != record['sha256']:
          raise ValueError(f'binary digest mismatch: {name}')
        _check_elf(binary, size)
  for name in names:
    (dest / name).chmod(0o755)
