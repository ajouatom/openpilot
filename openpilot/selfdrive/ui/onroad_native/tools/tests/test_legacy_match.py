"""기존 화면과 똑같이 적어 둔 목록이 함께 바뀌는지 본다. 한쪽만 바뀌면 그 모델에서 차선이 조용히 어긋난다."""
import re
from pathlib import Path

import pytest

NATIVE = Path(__file__).resolve().parents[2]
UI = NATIVE.parent
VERSION = re.compile(r'''["'](V\d+(?:\.\d+)+)["']''')


def native_heads() -> list[str]:
  text = (NATIVE / 'crates/ingest/src/derive/road.rs').read_text(encoding='utf-8')
  return VERSION.findall(re.search(r'const PARALLAX_HEADS:.*?;\s*$', text, re.S | re.M).group())


@pytest.mark.parametrize('renderer', ['onroad/model_renderer.py', 'mici/onroad/model_renderer.py'])
def test_the_same_models_bring_their_own_lanes(renderer):
  lists = re.findall(r"'parallaxHead', ''\) in \(([^)]*)\)", (UI / renderer).read_text(encoding='utf-8'))
  assert lists
  for heads in lists:
    assert VERSION.findall(heads) == native_heads()
