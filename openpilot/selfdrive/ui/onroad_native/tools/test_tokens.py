import json
import subprocess

import pytest

from openpilot.selfdrive.ui.onroad_native.tools import tokens


def number(value, description="", kind="number"):
  return {"type": kind, "value": value, "description": description}


def color(value="#F7F5F2"):
  return number(value, kind="color")


def rust(component=None, semantic=None):
  return tokens.generate({"semantic": semantic or {}, "component": component or {}})


def write_source(repo, component, semantic=None, primitive=None):
  source = repo / tokens.SOURCE_DIR
  (source / "components").mkdir(parents=True)
  files = {"primitive": primitive or {}, "semantic": semantic or {}, "components/box": component}
  for name, tree in files.items():
    (source / f"{name}.tokens.json").write_text(json.dumps(tree), encoding="utf-8")
  return source


@pytest.fixture
def outputs(tmp_path, monkeypatch):
  monkeypatch.setattr(tokens, "TOKENS_JSON", tmp_path / "tokens.json")
  monkeypatch.setattr(tokens, "TOKENS_RS", tmp_path / "tokens.rs")
  return tmp_path


def test_committed_rust_matches_json():
  assert tokens.main(["check"]) == 0


def test_check_fails_when_rust_is_stale_or_missing(outputs):
  data = {"commit": "0", "semantic": {"motion.floor": number(0.35)}, "component": {}}
  tokens.TOKENS_JSON.write_text(json.dumps(data), encoding="utf-8")
  assert tokens.main(["check"]) == 1
  assert tokens.main(["generate"]) == 0
  assert tokens.main(["check"]) == 0
  tokens.TOKENS_RS.write_text(tokens.TOKENS_RS.read_text(encoding="utf-8").replace("0.35", "0.36"), encoding="utf-8")
  assert tokens.main(["check"]) == 1


def test_aliases_are_resolved_and_primitives_dropped(tmp_path):
  source = write_source(
    tmp_path,
    primitive={"palette": {"ivory": {"$type": "color", "$value": "#F7F5F2"}}},
    semantic={"color": {"text": {"$type": "color", "$value": "{palette.ivory}", "$description": "글자"}}},
    component={"box": {"common": {"color": {"$type": "color", "$value": "{color.text}"}}}},
  )
  assert tokens.collect(source) == {
    "semantic": {"color.text": {"type": "color", "value": "#F7F5F2", "description": "글자"}},
    "component": {"box.common.color": color()},
  }


@pytest.mark.parametrize(("semantic", "value", "message"), [
  ({}, "{color.none}", "없는 토큰"),
  ({}, "{palette.ivory}", "primitive"),
  ({"a": {"$type": "color", "$value": "{b}"}, "b": {"$type": "color", "$value": "{a}"}}, "{a}", "서로를"),
])
def test_bad_aliases_are_rejected(tmp_path, semantic, value, message):
  component = {"box": {"common": {"color": {"$type": "color", "$value": value}}}}
  source = write_source(tmp_path, component, semantic, {"palette": {"ivory": {"$type": "color", "$value": "#F7F5F2"}}})
  with pytest.raises(tokens.TokenError, match=message):
    tokens.collect(source)


def test_import_records_commit_and_refuses_uncommitted_source(outputs):
  repo = outputs / "design"
  source = write_source(repo, {"box": {"common": {"size": {"$type": "dimension", "$value": 4}}}})
  identity = ["-c", "user.name=t", "-c", "user.email=t@example.com", "-c", "commit.gpgsign=false"]
  subprocess.run(["git", "init", "-q", str(repo)], check=True)
  tokens.git(repo, "add", ".")
  tokens.git(repo, *identity, "commit", "-q", "-m", "tokens")

  assert tokens.main(["import", str(repo)]) == 0
  saved = tokens.TOKENS_JSON.read_text(encoding="utf-8")
  assert json.loads(saved)["commit"] == tokens.git(repo, "rev-parse", "HEAD")

  (source / "semantic.tokens.json").write_text('{"x": {"$type": "number", "$value": 1}}', encoding="utf-8")
  assert tokens.main(["import", str(repo)]) == 1
  assert tokens.TOKENS_JSON.read_text(encoding="utf-8") == saved


@pytest.mark.parametrize(("name", "token", "expected"), [
  ("size", number(232, kind="dimension"), ("f32", "232.0")),
  ("ratio", number(0.0631), ("f32", "0.0631")),
  ("dashOffset", number(-3.4), ("f32", "-3.4")),
  ("show", number(200, kind="duration"), ("f32", "0.2")),
  ("settle", number(2000, kind="duration"), ("f32", "2.0")),
  ("label", number(700, kind="fontWeight"), ("u16", "700")),
  ("edgeSteps", number(14), ("usize", "14")),
  ("edgeStep", number(0.021), ("f32", "0.021")),
  ("ink", color("#f7f5f2"), ("Rgba", "Rgba::hex(0xF7F5F2)")),
])
def test_rust_value(name, token, expected):
  assert tokens.rust_value(name, token) == expected


@pytest.mark.parametrize(("name", "token"), [
  ("steps", number(1.5)),
  ("ink", color("#F7F5F2AA")),
  ("size", number("4px", kind="dimension")),
  ("word", number("안녕", kind="string")),
])
def test_values_without_rust_form_are_rejected(name, token):
  with pytest.raises(tokens.TokenError):
    tokens.rust_value(name, token)


def test_names():
  assert tokens.snake("lead-box") == "lead_box"
  assert tokens.snake("digitWidth3") == "digit_width3"
  assert tokens.snake("override") == "override_"
  assert tokens.constant("override") == "OVERRIDE"


def test_semantic_groups_become_modules_without_font_family():
  text = rust(semantic={
    "font.c3.hero": number(232, "현재속도", "dimension"),
    "font.family": number("Pretendard", kind="fontFamily"),
    "motion.show": number(200, "나타남", "duration"),
  })
  assert text == tokens.HEADER + """
pub mod font {
    pub mod c3 {
        /// 현재속도
        pub const HERO: f32 = 232.0;
    }
}

pub mod motion {
    /// 나타남 (초)
    pub const SHOW: f32 = 0.2;
}
"""


def test_component_splits_shared_and_device_values():
  text = rust({
    "lead-box.common.color": color(),
    "lead-box.common.alpha": number(0.5),
    "lead-box.c3.stroke": number(6.4),
    "lead-box.c3.maxX": number(1750),
    "lead-box.c4.alpha": number(0.7),
    "lead-box.c4.stroke": number(2.8, "굵기"),
    "lead-box.c4.ink": color("#000000"),
  })
  assert text == tokens.HEADER + """
pub mod lead_box {
    use super::*;

    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct Tokens {
        pub alpha: f32,
        pub color: Rgba,
        /// 굵기
        pub stroke: f32,
    }

    pub const C3: Tokens = Tokens { alpha: 0.5, color: Rgba::hex(0xF7F5F2), stroke: 6.4 };

    pub const C4: Tokens = Tokens { alpha: 0.7, color: Rgba::hex(0xF7F5F2), stroke: 2.8 };

    pub const fn get(device: Device) -> &'static Tokens {
        match device {
            Device::C3 => &C3,
            Device::C4 => &C4,
        }
    }

    /// C3 에만 있는 값
    pub mod c3 {
        pub const MAX_X: f32 = 1750.0;
    }

    /// C4 에만 있는 값
    pub mod c4 {
        use super::Rgba;

        pub const INK: Rgba = Rgba::hex(0x000000);
    }
}
"""


def test_single_device_component_has_one_constant():
  text = rust({"state-glow.common.rise": number(0.4), "state-glow.c3.wideX": number(0.56)})
  assert "pub const C3: Tokens = Tokens { rise: 0.4, wide_x: 0.56 };" in text
  assert "C4" not in text
  assert "fn get" not in text


def test_component_without_device_groups_uses_common():
  text = rust({"scrim.common.steps": number(6)})
  assert "pub const COMMON: Tokens = Tokens { steps: 6 };" in text
  assert "fn get" not in text


def test_device_exception_keeps_both_devices():
  text = rust({"camera.common.gamma": number(0.78125), "camera.c4.contrast": number(1.2)})
  assert "pub const C3: Tokens = Tokens { gamma: 0.78125 };" in text
  assert "pub const C4: Tokens = Tokens { gamma: 0.78125 };" in text
  assert "pub mod c3 " not in text
  assert "pub const CONTRAST: f32 = 1.2;" in text


@pytest.mark.parametrize("component", [
  {"box.common.maxX": number(1), "box.common.max-x": number(2)},
  {"box.c3.edge": number(1), "box.c4.edge": color()},
  {"box.c5.edge": number(1)},
])
def test_ambiguous_components_are_rejected(component):
  with pytest.raises(tokens.TokenError):
    rust(component)


# 폭은 rustfmt 1.94 (max_width 110) 로 확인한 경계다
@pytest.mark.parametrize(("name_length", "line_count"), [(62, 1), (63, 2), (85, 2), (86, 3)])
def test_long_constant_breaks_like_rustfmt(name_length, line_count):
  assert len(tokens.tokens_const("COMMON", {"a" * name_length: number(1.5)})) == line_count
