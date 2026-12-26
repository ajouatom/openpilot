#!/usr/bin/env python3
"""Download the pinned Rust toolchain once and print where it is.

Exit: 0 ready, 1 cannot be installed here, 3 no connection, worth another try.
"""
import argparse
import hashlib
import http.client
import os
from pathlib import Path
import shutil
import sys
import tarfile
import urllib.error
import urllib.request

HERE = Path(__file__).resolve().parent
SOURCE = 'https://static.rust-lang.org/dist/'
NEEDED_BYTES = 2_000_000_000  # archives, unpacked files and room for the first build
SILENCE = 30  # seconds without a byte


def sha256(path: Path) -> str:
  with path.open('rb') as f:
    return hashlib.file_digest(f, 'sha256').hexdigest()


def download(url: str, digest: str, path: Path) -> None:
  """A complete archive from an earlier try is kept; anything else is fetched again."""
  if path.is_file() and sha256(path) == digest:
    return
  with urllib.request.urlopen(url, timeout=SILENCE) as answer, path.open('wb') as f:
    shutil.copyfileobj(answer, f, 1 << 20)
    if f.tell() != int(answer.headers.get('Content-Length', f.tell())):
      raise ConnectionError(f'{path.name} was cut off')
  if sha256(path) != digest:
    path.unlink()
    raise ValueError(f'{path.name} does not match SHA256SUMS')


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


def install(store: Path, source: str) -> Path:
  version = (HERE / 'VERSION').read_text().strip()
  root = store / 'toolchain'
  target = root / version
  if target.is_dir():
    return target

  archives = [line.split() for line in (HERE / 'SHA256SUMS').read_text().splitlines()]
  downloads = root / f'.{version}.download'
  downloads.mkdir(parents=True, exist_ok=True)
  # What a power cut left behind, and versions that are no longer used.
  for old in root.iterdir():
    if old != downloads:
      shutil.rmtree(old)
  if shutil.disk_usage(root).free < NEEDED_BYTES:
    raise OSError(f'not enough free space in {store}')

  partial = root / f'.{version}.partial'
  for digest, name in archives:
    download(source + name, digest, downloads / name)
  for _, name in archives:
    unpack(downloads / name, partial)
  # The final name must only ever hold complete files, also after a power cut.
  os.sync()
  partial.rename(target)
  shutil.rmtree(downloads)
  os.sync()
  return target


def main() -> int:
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('store', type=Path)
  try:
    print(install(parser.parse_args().store, os.environ.get('CARROT_RUST_SOURCE', SOURCE)))
  except (urllib.error.URLError, http.client.HTTPException, TimeoutError, ConnectionError) as error:
    print(f'Rust download failed: {error}', file=sys.stderr)
    return 3
  except (OSError, ValueError, tarfile.TarError, EOFError) as error:
    print(f'Rust toolchain unavailable: {error}', file=sys.stderr)
    return 1
  return 0


if __name__ == '__main__':
  raise SystemExit(main())
