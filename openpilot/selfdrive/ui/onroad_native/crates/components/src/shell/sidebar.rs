//! C3 에서 도로 화면을 누르면 왼쪽에 열리는 사이드바. `layouts/sidebar.py`

use model::{Network, ServerLink, SidebarStatus, Thermal};
use scene::{ImageId, Painter, Point, Rect, Rgba};

use super::Language;
use super::type_match::{Line, line_height};
use super::words::Word;
use crate::Ui;

/// 열리면 도로 화면이 왼쪽에서 이만큼 좁아진다.
pub const WIDTH: f32 = 300.0;

const SETTINGS: Rect = Rect::new(50.0, 35.0, 200.0, 117.0);
/// 그림은 비율을 지켜 누르는 자리보다 좁다
const SETTINGS_IMAGE: Rect = Rect::new(50.0, 35.0, 190.0, 117.0);
const CARROT_WEB: Rect = Rect::new(60.0, 860.0, 180.0, 180.0);
const MICROPHONE: Rect = Rect::new(170.0, 245.0, 75.0, 40.0);
const MICROPHONE_ICON: f32 = 30.0;
/// 누르는 동안 버튼 그림과 마이크 바탕의 진하기
const PRESSED_IMAGE: f32 = 166.0 / 255.0;
const PRESSED_PLATE: f32 = 165.0 / 255.0;

const FIRST_DOT: Point = Point::new(71.0, 209.0);
const DOT_STEP: f32 = 37.0;
const DOT_RADIUS: f32 = 13.0;
const NETWORK_TEXT: Point = Point::new(58.0, 247.0);
const NETWORK_GAP: f32 = 8.0;

const METRIC_TOPS: [f32; 3] = [338.0, 496.0, 654.0];
const METRIC_X: f32 = 30.0;
const METRIC_WIDTH: f32 = 240.0;
const METRIC_HEIGHT: f32 = 126.0;
const METRIC_ROUNDNESS: f32 = 0.3;
const METRIC_BORDER: f32 = 2.0;
/// 왼쪽 색 띠. 둥근 네모의 왼쪽 끝만 보인다
const EDGE_INSET: f32 = 4.0;
const EDGE_WIDTH: f32 = 18.0;
const EDGE_SHAPE: (f32, f32) = (100.0, 118.0);
/// 글자는 색 띠를 뺀 자리의 가운데에 선다
const METRIC_TEXT_LEFT: f32 = 22.0;
const METRIC_TEXT_GAP: f32 = 8.0;

const TEXT_SIZE: f32 = 35.0;
const NETWORK_WEIGHT: u16 = 400;
const METRIC_WEIGHT: u16 = 600;

const BACKGROUND: Rgba = Rgba::hex(0x000000);
const WHITE: Rgba = Rgba::hex(0xffffff);
const GRAY: Rgba = Rgba::hex(0x545454);
const WARNING: Rgba = Rgba::hex(0xDACA25);
const DANGER: Rgba = Rgba::hex(0xC92231);
const BORDER: Rgba = WHITE.alpha(85.0 / 255.0);

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Button {
    /// 설정의 장치 화면
    Settings,
    CarrotWeb,
    /// 설정의 토글 화면. 소리를 녹음하는 동안만 있다
    Microphone,
}

/// 이 점에 있는 버튼. 기존 UI 는 손을 뗀 점으로 정한다.
pub fn hit(status: &SidebarStatus, at: Point) -> Option<Button> {
    let inside = |r: Rect| (r.x..r.right()).contains(&at.x) && (r.y..r.bottom()).contains(&at.y);
    if inside(SETTINGS) {
        Some(Button::Settings)
    } else if inside(CARROT_WEB) {
        Some(Button::CarrotWeb)
    } else if status.recording_audio && inside(MICROPHONE) {
        Some(Button::Microphone)
    } else {
        None
    }
}

/// 상자 하나에 적을 두 줄과 띠의 색.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Metric {
    label: Word,
    value: Word,
    color: Rgba,
}

/// 온도, 차량, 연결. 위에서부터.
fn resolve(status: &SidebarStatus) -> [Metric; 3] {
    let metric = |label, value, color| Metric { label, value, color };
    [
        match status.thermal {
            Thermal::Good => metric(Word::Temp, Word::Good, WHITE),
            Thermal::Warm => metric(Word::Temp, Word::Ok, WARNING),
            Thermal::Hot => metric(Word::Temp, Word::High, DANGER),
        },
        match status.panda_missing {
            true => metric(Word::No, Word::Panda, DANGER),
            false => metric(Word::Vehicle, Word::Online, WHITE),
        },
        match status.server {
            ServerLink::Offline => metric(Word::Connect, Word::Offline, WARNING),
            ServerLink::Online => metric(Word::Connect, Word::Online, WHITE),
            ServerLink::Lost => metric(Word::Connect, Word::Error, DANGER),
        },
    ]
}

fn network_word(network: Network) -> Word {
    match network {
        Network::None => Word::NoNetwork,
        Network::Wifi => Word::Wifi,
        Network::Ethernet => Word::Ethernet,
        Network::Cell2G => Word::Cell2G,
        Network::Cell3G => Word::Cell3G,
        Network::Cell4G => Word::Cell4G,
        Network::Cell5G => Word::Cell5G,
        Network::Unknown => Word::Unknown,
    }
}

/// `pressed`는 지금 누르고 있는 버튼이다. 사이드바 안에서 누르기 시작했을 때만 준다.
pub fn draw(ui: &Ui<'_>, language: Language, pressed: Option<Button>, p: &mut Painter<'_>) {
    let status = &ui.now.shell.sidebar;
    p.fill_rect(Rect::new(0.0, 0.0, WIDTH, ui.height()), BACKGROUND);
    for (button, image, area) in [
        (Button::Settings, ImageId::SidebarSettings, SETTINGS_IMAGE),
        (Button::CarrotWeb, ImageId::SidebarCarrotWeb, CARROT_WEB),
    ] {
        let alpha = if pressed == Some(button) { PRESSED_IMAGE } else { 1.0 };
        p.image(image, area.center(), area.w, area.h).faded(alpha).draw();
    }
    draw_network(ui, language, p);
    if status.recording_audio {
        draw_microphone(pressed == Some(Button::Microphone), p);
    }
    for (metric, top) in resolve(status).into_iter().zip(METRIC_TOPS) {
        draw_metric(ui, language, metric, top, p);
    }
}

fn draw_microphone(pressed: bool, p: &mut Painter<'_>) {
    let alpha = if pressed { PRESSED_PLATE } else { 1.0 };
    p.fill_rounded(MICROPHONE, MICROPHONE.h / 2.0, DANGER.alpha(alpha));
    p.image(ImageId::SidebarMicrophone, MICROPHONE.center(), MICROPHONE_ICON, MICROPHONE_ICON).draw();
}

fn draw_network(ui: &Ui<'_>, language: Language, p: &mut Painter<'_>) {
    let status = &ui.now.shell.sidebar;
    for i in 0..5 {
        let color = if i < status.signal { WHITE } else { GRAY };
        p.fill_circle(Point::new(FIRST_DOT.x + DOT_STEP * f32::from(i), FIRST_DOT.y), DOT_RADIUS, color);
    }
    let end = if status.recording_audio { MICROPHONE.x } else { WIDTH };
    let area = Rect::new(NETWORK_TEXT.x, NETWORK_TEXT.y, end - NETWORK_GAP - NETWORK_TEXT.x, 0.0);
    let text = language.say(network_word(status.network));
    Line { text, size: TEXT_SIZE, weight: NETWORK_WEIGHT, color: WHITE }.draw_left(ui, language, area, p);
}

fn draw_metric(ui: &Ui<'_>, language: Language, metric: Metric, top: f32, p: &mut Painter<'_>) {
    let (w, h) = EDGE_SHAPE;
    let edge = Rect::new(METRIC_X + EDGE_INSET, top + EDGE_INSET, w, h);
    p.clip(Some(Rect::new(edge.x, top, EDGE_WIDTH, METRIC_HEIGHT)));
    p.fill_rounded(edge, w * METRIC_ROUNDNESS / 2.0, metric.color);
    p.clip(None);

    // 기존 UI 의 테두리는 상자 바깥쪽에 붙는다.
    let frame = Rect::new(METRIC_X, top, METRIC_WIDTH, METRIC_HEIGHT);
    let radius = METRIC_HEIGHT * METRIC_ROUNDNESS / 2.0 + METRIC_BORDER / 2.0;
    p.stroke_rounded(frame.grown(METRIC_BORDER / 2.0), radius, METRIC_BORDER, BORDER);

    let line = line_height(ui.device, TEXT_SIZE);
    let left = frame.x + METRIC_TEXT_LEFT + METRIC_TEXT_GAP;
    let width = frame.w - METRIC_TEXT_LEFT - METRIC_TEXT_GAP * 2.0;
    for (word, above) in [(metric.label, 1.0), (metric.value, 0.0)] {
        let area = Rect::new(left, top + frame.h / 2.0 - line * above, width, line);
        Line { text: language.say(word), size: TEXT_SIZE, weight: METRIC_WEIGHT, color: WHITE }
            .draw_centered(ui, language, area, p);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ui::testing::{fonts, ui};
    use model::{Device, UiSnapshot};
    use scene::Scene;

    #[test]
    fn points_find_their_buttons() {
        let quiet = SidebarStatus::default();
        let recording = SidebarStatus { recording_audio: true, ..quiet };
        for (x, y, expected) in [
            (50.0, 35.0, Some(Button::Settings)),
            (249.9, 151.9, Some(Button::Settings)),
            (250.0, 100.0, None),
            (150.0, 152.0, None),
            (60.0, 860.0, Some(Button::CarrotWeb)),
            (239.0, 1039.0, Some(Button::CarrotWeb)),
            (150.0, 1040.0, None),
            (200.0, 260.0, None),
            (400.0, 100.0, None),
        ] {
            assert_eq!(hit(&quiet, Point::new(x, y)), expected, "{x} {y}");
        }
        assert_eq!(hit(&recording, Point::new(200.0, 260.0)), Some(Button::Microphone));
        assert_eq!(hit(&recording, Point::new(245.0, 260.0)), None);
        assert_eq!(hit(&recording, Point::new(100.0, 100.0)), Some(Button::Settings));
    }

    #[test]
    fn states_pick_words_and_colors() {
        let of = |thermal, panda_missing, server| {
            resolve(&SidebarStatus { thermal, panda_missing, server, ..SidebarStatus::default() })
                .map(|metric| (metric.label, metric.value, metric.color))
        };
        assert_eq!(
            of(Thermal::Good, false, ServerLink::Offline),
            [
                (Word::Temp, Word::Good, WHITE),
                (Word::Vehicle, Word::Online, WHITE),
                (Word::Connect, Word::Offline, WARNING)
            ]
        );
        assert_eq!(
            of(Thermal::Hot, true, ServerLink::Lost),
            [
                (Word::Temp, Word::High, DANGER),
                (Word::No, Word::Panda, DANGER),
                (Word::Connect, Word::Error, DANGER)
            ]
        );
        let [temperature, _, server] = of(Thermal::Warm, false, ServerLink::Online);
        assert_eq!(temperature, (Word::Temp, Word::Ok, WARNING));
        assert_eq!(server, (Word::Connect, Word::Online, WHITE));
    }

    #[test]
    fn words_stay_beside_the_microphone_in_every_language() {
        let fonts = fonts();
        for code in ["ko", "en", "de", "fr", "th", "uk", "tr"] {
            let mut now = UiSnapshot::default();
            (now.shell.sidebar.network, now.shell.sidebar.recording_audio) = (Network::Wifi, true);
            let mut scene = Scene::default();
            draw_network(
                &ui(&now, Device::C3, 0.0, &fonts),
                Language::from_code(code),
                &mut Painter::new(&mut scene),
            );
            assert!(scene.glyphs.iter().all(|glyph| glyph.x < MICROPHONE.x), "{code}");
        }
    }
}
