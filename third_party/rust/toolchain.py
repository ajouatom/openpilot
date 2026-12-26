#!/usr/bin/env python3
"""Unpack the bundled Rust toolchain once and print where it is. No network."""
import argparse
import hashlib
import os
from pathlib import Path
import shutil
import sys
import tarfile

HERE = Path(__file__).resolve().parent
NEEDED_BYTES = 1_500_000_000  # unpacked size plus room for the first build


def sha256(path: Path) -> str:
  with path.open('rb') as f:
    return hashlib.file_digest(f, 'sha256').hexdigest()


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


def install(store: Path, source: Path = HERE) -> Path:
  version = (source / 'VERSION').read_text().strip()
  root = store / 'toolchain'
  target = root / version
  if target.is_dir():
    return target

  archives = [line.split() for line in (source / 'SHA256SUMS').read_text().splitlines()]
  for digest, name in archives:
    if sha256(source / name) != digest:
      raise ValueError(f'{name} does not match SHA256SUMS')

  root.mkdir(parents=True, exist_ok=True)
  # What a power cut left behind, and versions that are no longer bundled.
  for old in root.iterdir():
    shutil.rmtree(old)
  if shutil.disk_usage(root).free < NEEDED_BYTES:
    raise OSError(f'not enough free space in {store}')

  partial = root / f'.{version}.partial'
  for _, name in archives:
    unpack(source / name, partial)
  # The final name must only ever hold complete files, also after a power cut.
  os.sync()
  partial.rename(target)
  os.sync()
  return target


def main() -> int:
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('store', type=Path)
  try:
    print(install(parser.parse_args().store))
  except (OSError, ValueError, tarfile.TarError, EOFError) as error:
    print(f'Rust toolchain unavailable: {error}', file=sys.stderr)
    return 1
  return 0


if __name__ == '__main__':
  raise SystemExit(main())
