#!/usr/bin/env python3
"""인터넷 없이 빌드하도록 외부 crate 소스를 vendor/ 에 받는다. Cargo.lock 을 바꾼 뒤 리눅스에서 다시 부른다.

  vendor.py            vendor/ 를 새로 만든다
  vendor.py --check    Cargo.lock 과 vendor/ 의 목록이 같은지만 본다. 인터넷을 쓰지 않는다

cargo vendor 는 윈도우·웹 전용 crate 까지 모두 받는다. 리눅스에서 컴파일하지 않는 crate 는 이름만 남기고 속을 비운다.
"""
import argparse
import json
import re
import shutil
import subprocess
import sys
import tomllib
from pathlib import Path

WORKSPACE = Path(__file__).resolve().parents[1]
VENDOR = WORKSPACE / 'vendor'
TARGETS = ('x86_64-unknown-linux-gnu', 'aarch64-unknown-linux-gnu')
CONFIG = """# 외부 crate 는 vendor/ 에서만 읽는다. 갱신은 tools/vendor.py
[source.crates-io]
replace-with = "vendored-sources"

[source.vendored-sources]
directory = "vendor"
"""


def used_crates() -> set[tuple[str, str]]:
  """리눅스 두 구조에서 실제로 컴파일하는 crate 의 이름과 버전."""
  used = set()
  for target in TARGETS:
    tree = subprocess.run(['cargo', 'tree', '--workspace', '--all-features', '--locked', '--target', target, '--prefix', 'none',
                           '--no-dedupe', '--format', '{p}'], cwd=WORKSPACE, check=True, capture_output=True, text=True).stdout
    used |= {(name, version) for name, version in re.findall(r'^(\S+) v(\S+)', tree, re.MULTILINE)}
  return used


def locked_crates() -> set[tuple[str, str]]:
  lock = tomllib.loads((WORKSPACE / 'Cargo.lock').read_text(encoding='utf-8'))
  return {(package['name'], package['version']) for package in lock['package'] if 'source' in package}


def vendored_crates(vendor: Path = VENDOR) -> dict[tuple[str, str], Path]:
  found = {}
  for manifest in vendor.glob('*/Cargo.toml'):
    package = tomllib.loads(manifest.read_text(encoding='utf-8'))['package']
    found[package['name'], package['version']] = manifest.parent
  return found


def hollow_out(crate: Path) -> None:
  """cargo 가 의존 관계를 풀 때는 Cargo.toml 만 읽는다. 컴파일하면 바로 실패하게 두어 잘못 비운 것을 알아챈다."""
  manifest = (crate / 'Cargo.toml').read_text(encoding='utf-8')
  checksum = json.loads((crate / '.cargo-checksum.json').read_text(encoding='utf-8'))
  shutil.rmtree(crate)
  (crate / 'src').mkdir(parents=True)
  write(crate / 'Cargo.toml', manifest)
  write(crate / 'src/lib.rs', 'compile_error!("리눅스에서 쓰지 않는 crate 라 비워 두었다. tools/vendor.py 참고");\n')
  write(crate / '.cargo-checksum.json', json.dumps({'files': {}, 'package': checksum['package']}))


def drop_toolchain(crate: Path) -> None:
  """crate 가 자기 개발용으로 적어 둔 Rust 버전을 지운다. rustup 이 있으면 그 버전을 인터넷에서 받으려 한다."""
  listed = json.loads((crate / '.cargo-checksum.json').read_text(encoding='utf-8'))
  for name in ('rust-toolchain', 'rust-toolchain.toml'):
    if listed['files'].pop(name, None):
      (crate / name).unlink()
      write(crate / '.cargo-checksum.json', json.dumps(listed))


def write(path: Path, text: str) -> None:
  path.write_text(text, encoding='utf-8', newline='\n')


def update() -> None:
  used = used_crates()
  config = WORKSPACE / '.cargo/config.toml'
  config.unlink(missing_ok=True)  # 있으면 crates.io 대신 옛 vendor 를 읽는다
  shutil.rmtree(VENDOR, ignore_errors=True)
  subprocess.run(['cargo', 'vendor', '--locked', '--quiet', 'vendor'], cwd=WORKSPACE, check=True, stdout=subprocess.DEVNULL)
  for crate, folder in vendored_crates().items():
    if crate in used:
      drop_toolchain(folder)
    else:
      hollow_out(folder)
  config.parent.mkdir(exist_ok=True)
  write(config, CONFIG)


def main() -> int:
  parser = argparse.ArgumentParser(description='Vendored crates')
  parser.add_argument('--check', action='store_true')
  if not parser.parse_args().check:
    update()
  locked, vendored = locked_crates(), set(vendored_crates())
  for name, version in sorted(locked ^ vendored):
    print(f'{name} {version} is only in {"Cargo.lock" if (name, version) in locked else "vendor/"}', file=sys.stderr)
  return int(locked != vendored)


if __name__ == '__main__':
  sys.exit(main())
