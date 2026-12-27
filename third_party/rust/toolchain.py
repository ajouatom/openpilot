#!/usr/bin/env python3
"""Download the pinned Rust toolchain once and print where it is.

An unfinished download is continued by the next call. The archives stay, so a later install needs no network.

Exit: 0 ready, 1 cannot be installed here, 3 no connection or out of time, worth another try.
"""
import argparse
import hashlib
import http.client
import os
from pathlib import Path
import shutil
import sys
import tarfile
import time
import urllib.error
import urllib.request

HERE = Path(__file__).resolve().parent
SOURCE = 'https://static.rust-lang.org/dist/'
NEEDED_BYTES = 2_000_000_000  # archives, unpacked files and room for the first build
SILENCE = 10  # seconds without a byte
RETRY = 3  # seconds
OFFLINE = 15  # seconds to wait for a connection, unless --seconds is shorter


def sha256(path: Path) -> str:
  with path.open('rb') as f:
    return hashlib.file_digest(f, 'sha256').hexdigest()


def fetch(url: str, partial: Path, deadline: float) -> None:
  """Add what is missing to the partial file."""
  have = partial.stat().st_size if partial.exists() else 0
  request = urllib.request.Request(url, headers={'Range': f'bytes={have}-'} if have else {})
  try:
    answer = urllib.request.urlopen(request, timeout=SILENCE)
  except urllib.error.HTTPError as error:
    if error.code == 416:  # nothing is missing
      return
    raise
  with answer, partial.open('ab' if answer.status == 206 else 'wb') as f:
    missing = int(answer.headers.get('Content-Length', 0))
    while block := answer.read(1 << 16):
      f.write(block)
      missing -= len(block)
      if time.monotonic() > deadline:
        raise TimeoutError('out of time, the next call continues here')
    if missing > 0:
      raise ConnectionError(f'{partial.name} was cut off')


def download(url: str, digest: str, path: Path, deadline: float) -> None:
  if path.is_file() and sha256(path) == digest:
    return
  partial = path.with_name(f'{path.name}.partial')
  offline = time.monotonic() + OFFLINE
  while True:
    had = partial.stat().st_size if partial.exists() else 0
    try:
      fetch(url, partial, deadline)
      break
    except (urllib.error.URLError, http.client.HTTPException, TimeoutError, ConnectionError):
      if partial.exists() and partial.stat().st_size != had:  # it was connected, so wait for it to come back
        offline = time.monotonic() + OFFLINE
      if time.monotonic() + RETRY > min(deadline, offline):
        raise
      time.sleep(RETRY)
  if sha256(partial) != digest:
    partial.unlink()
    raise ValueError(f'{path.name} does not match SHA256SUMS')
  partial.rename(path)


def unpack(archive: Path, destination: Path) -> None:
  # Each archive is an installer: <name>/<component>/{bin,lib,share,manifest.in}.
  # Only bin and lib are needed to compile; the documentation stays packed.
  with tarfile.open(archive, 'r|xz') as tar:
    for member in tar:
      parts = Path(member.name).parts
      if len(parts) > 3 and parts[2] in ('bin', 'lib'):
        member.name = str(Path(*parts[2:]))
        if member.islnk():
          member.linkname = str(Path(*Path(member.linkname).parts[2:]))
        tar.extract(member, destination, filter='data')


def install(store: Path, source: str, seconds: float) -> Path:
  version = (HERE / 'VERSION').read_text().strip()
  root = store / 'toolchain'
  target = root / version
  if target.is_dir():
    return target

  deadline = time.monotonic() + seconds
  archives = [line.split() for line in (HERE / 'SHA256SUMS').read_text().splitlines()]
  names = {name for _, name in archives}
  downloads = store / 'archives'
  root.mkdir(parents=True, exist_ok=True)
  downloads.mkdir(exist_ok=True)
  # What a power cut left behind, and versions that are no longer used.
  for old in root.iterdir():
    shutil.rmtree(old)
  for old in downloads.iterdir():
    if old.name.removesuffix('.partial') not in names:
      old.unlink()
  if shutil.disk_usage(root).free < NEEDED_BYTES:
    raise OSError(f'not enough free space in {store}')

  for digest, name in archives:
    download(source + name, digest, downloads / name, deadline)
  partial = root / f'.{version}.partial'
  for _, name in archives:
    unpack(downloads / name, partial)
  # The final name must only ever hold complete files, also after a power cut.
  os.sync()
  partial.rename(target)
  os.sync()
  return target


def main() -> int:
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('store', type=Path)
  parser.add_argument('--seconds', type=float, default=float('inf'), help='for the whole download')
  args = parser.parse_args()
  try:
    print(install(args.store, os.environ.get('CARROT_RUST_SOURCE', SOURCE), args.seconds))
  except (urllib.error.URLError, http.client.HTTPException, TimeoutError, ConnectionError) as error:
    print(f'Rust download stopped: {error}', file=sys.stderr)
    return 3
  except (OSError, ValueError, tarfile.TarError, EOFError) as error:
    print(f'Rust toolchain unavailable: {error}', file=sys.stderr)
    return 1
  return 0


if __name__ == '__main__':
  raise SystemExit(main())
