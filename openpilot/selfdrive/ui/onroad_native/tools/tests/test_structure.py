"""crate 사이의 방향과 unsafe 를 쓸 수 있는 자리를 지킨다. 문서는 바뀌어도 코드는 이 표를 넘지 못한다."""
import re
import tomllib
from pathlib import Path

import pytest

CRATES = Path(__file__).resolve().parents[2] / 'crates'

# 아래층은 위층을 모른다.
ALLOWED = {
  'model': set(),
  'scene': set(),
  'platform': {'model'},
  'components': {'model', 'scene'},
  'raster': {'scene', 'webgl'},
  'ingest': {'model'},
  'recorder': set(),
  'webgl': set(),
  'replay': {'components', 'model', 'platform', 'raster', 'scene'},
  'app': {'components', 'ingest', 'model', 'platform', 'raster', 'recorder', 'scene'},
}
UNSAFE = {'platform', 'ingest', 'raster', 'recorder', 'app', 'webgl'}
# 그리는 코드가 메시지나 파일을 직접 읽지 않게 한다.
PURE = {'model', 'scene', 'components'}
# 폴백 글꼴은 커서 그 글자가 처음 나올 때만 읽는다.
LAZY_FONTS = {'scene/src/font.rs'}
OUTSIDE = re.compile(r'\bstd::(fs|net|process|env|thread)\b')


def crates() -> list[str]:
  return sorted(path.name for path in CRATES.iterdir() if path.is_dir())


def sources(crate: str) -> dict[str, str]:
  return {path.relative_to(CRATES).as_posix(): path.read_text(encoding='utf-8') for path in (CRATES / crate / 'src').rglob('*.rs')}


def test_every_crate_is_listed():
  assert crates() == sorted(ALLOWED)


@pytest.mark.parametrize('crate', sorted(ALLOWED))
def test_dependencies_point_down(crate):
  manifest = tomllib.loads((CRATES / crate / 'Cargo.toml').read_text(encoding='utf-8'))
  assert set(manifest.get('dependencies', {})) & set(ALLOWED) <= ALLOWED[crate]


@pytest.mark.parametrize('crate', sorted(set(ALLOWED) - UNSAFE))
def test_safe_crates_forbid_unsafe(crate):
  assert '#![forbid(unsafe_code)]' in (CRATES / crate / 'src/lib.rs').read_text(encoding='utf-8')


@pytest.mark.parametrize('crate', sorted(PURE))
def test_pure_crates_do_not_reach_outside(crate):
  code = {name: text.split('#[cfg(test)]')[0] for name, text in sources(crate).items()}
  assert {name for name, text in code.items() if OUTSIDE.search(text)} <= LAZY_FONTS
