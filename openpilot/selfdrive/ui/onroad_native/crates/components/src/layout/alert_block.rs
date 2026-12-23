//! 경고 글자의 자리. 경고는 어떤 말로도 잘라내지 않고, 길면 글자를 줄이거나 줄을 나눈다.

use arrayvec::ArrayVec;
use model::{Alert, AlertSize};

use crate::state::alert_color;
use crate::tokens::alert;
use crate::{Look, Ui};

/// 위쪽 판 아래로 내려간 경고와 판 사이. 글자 크기 대비
const CLEAR: f32 = 1.05;

/// 첫 줄이 한 줄일 때와 두 줄일 때의 자리. 모두 기준선이다.
struct Place {
    size: f32,
    /// 이보다 작아질 바에는 두 줄로 나눈다
    min_size: f32,
    width: f32,
    one: f32,
    two: f32,
    gap: f32,
    /// 마지막 제목 줄에서 둘째 문장까지
    drop: [f32; 2],
    sub_width: f32,
}

impl Place {
    fn of(ui: &Ui<'_>, size: AlertSize) -> Self {
        let t = alert::get(ui.device);
        let width = ui.width();
        match (ui.is_c3(), size) {
            (true, AlertSize::Full) => {
                let one = ui.height() / 2.0 - 16.0;
                Self {
                    size: t.full_size,
                    min_size: 112.0,
                    width: width - 180.0,
                    one,
                    two: one - 74.0,
                    gap: 126.0,
                    drop: [112.0; 2],
                    sub_width: width - 220.0,
                }
            }
            (true, size) => Self {
                size: if size == AlertSize::Mid { alert::c3::MID_SIZE } else { t.small_size },
                min_size: if size == AlertSize::Mid { 84.0 } else { 60.0 },
                width: alert::c3::MAX_WIDTH.min(width - 120.0),
                one: alert::c3::TITLE_Y,
                two: alert::c3::TITLE_Y,
                gap: if size == AlertSize::Mid { 94.0 } else { 68.0 },
                drop: [alert::c3::SUB_Y - alert::c3::TITLE_Y; 2],
                sub_width: alert::c3::MAX_WIDTH.min(width - 120.0),
            },
            (false, AlertSize::Full) => Self {
                size: t.full_size,
                min_size: alert::c4::FULL_MIN_SIZE,
                width: width - 44.0,
                one: 122.0,
                two: 100.0,
                gap: 44.0,
                drop: [44.0, 40.0],
                sub_width: width - 40.0,
            },
            (false, _) => Self {
                size: t.small_size,
                min_size: alert::c4::MIN_SIZE,
                width: width - 28.0,
                one: 130.0,
                two: 112.0,
                gap: 40.0,
                drop: [40.0, 34.0],
                sub_width: width - 28.0,
            },
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AlertLine<'t> {
    pub text: &'t str,
    pub y: f32,
    pub look: Look,
}

/// 위에서 아래로 놓인 줄들. 제목 뒤에 둘째 문장이 온다.
#[derive(Clone, Debug, PartialEq)]
pub struct AlertBlock<'t> {
    pub lines: ArrayVec<AlertLine<'t>, 4>,
}

impl<'t> AlertBlock<'t> {
    pub fn new(ui: &Ui<'_>, shown: &'t Alert) -> Self {
        let t = alert::get(ui.device);
        let place = Place::of(ui, shown.size);
        let (first, second) = ui.alert_text(shown);
        let ink = if shown.size == AlertSize::Full { t.info } else { alert_color(shown) };
        let title = Look::value(place.size, ink).centered().within(place.width);
        let (size, rows) = ui.fit_lines(first, &title, place.min_size);
        let two = rows.second.is_some();
        let top = if two { place.two } else { place.one };
        // 충격 안내가 위를 덮는 동안에는 그 아래로 내려간다.
        let top = if ui.covered > 0.0 { top.max(ui.covered + size * CLEAR) } else { top };
        let mut lines = ArrayVec::new();
        for (text, y) in rows.iter().zip([top, top + place.gap]) {
            lines.push(AlertLine { text, y, look: Look { size, ..title } });
        }
        // C3 의 작은 안내는 한 문장만 적는다.
        let second = if ui.is_c3() && shown.size == AlertSize::Small { "" } else { second };
        if !second.is_empty() {
            let sub = Look::text(t.sub_size, t.sub).centered().within(place.sub_width);
            let (size, rows) = ui.fit_lines(second, &sub, t.sub_size * 0.78);
            let top = lines[usize::from(two)].y + place.drop[usize::from(two)];
            for (text, y) in rows.iter().zip([top, top + size * 1.12]) {
                lines.push(AlertLine { text, y, look: Look { size, ..sub } });
            }
        }
        Self { lines }
    }

    /// 마지막 줄의 기준선.
    pub fn end(&self) -> f32 {
        self.lines.last().map_or(0.0, |line| line.y)
    }

    /// 가장 넓은 줄의 반폭.
    pub fn half_width(&self, ui: &Ui<'_>) -> f32 {
        let widths = self.lines.iter().map(|line| ui.text_width(line.text, line.look.size, line.look.weight));
        widths.fold(0.0, f32::max) / 2.0
    }
}
