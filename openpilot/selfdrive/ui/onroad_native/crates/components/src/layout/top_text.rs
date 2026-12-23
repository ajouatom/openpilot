//! 위쪽 가운데 글자(상태 줄 · 경고 · 자동 방향지시등 안내)가 끝나는 높이.

use super::AlertBlock;
use crate::Ui;
use crate::tokens::{alert, auto_signal};

/// 자동 방향지시등 안내의 기준선. 경고가 있으면 그 아래로 내려간다.
pub fn indicator_y(ui: &Ui<'_>) -> f32 {
    let y = auto_signal::get(ui.device).y;
    let gap = if ui.is_c3() { UNDER_ALERT } else { UNDER_IMPACT_C4 };
    match ui.now.drive.alert.as_ref().filter(|_| ui.is_c3()) {
        // 경고와 안내의 사이는 경고가 몇 줄이든 같다.
        Some(alert) => AlertBlock::new(ui, alert).end() + gap,
        None if ui.covered > 0.0 => y.max(ui.covered + gap),
        None => y,
    }
}

const UNDER_ALERT: f32 = auto_signal::c3::Y_UNDER_ALERT - alert::c3::TITLE_Y;
/// C4 는 화면이 낮아 충격 안내 바로 아래에 둔다
const UNDER_IMPACT_C4: f32 = 24.0;
const STATUS_ROW_END: f32 = 214.0;
const BELOW: f32 = 30.0;
const LOWEST: f32 = 580.0;

/// C3 에서 앞차 박스가 올라갈 수 있는 가장 높은 자리.
pub fn top_text_end(ui: &Ui<'_>) -> f32 {
    let mut end = STATUS_ROW_END;
    if let Some(shown) = &ui.now.drive.alert {
        end = BELOW + AlertBlock::new(ui, shown).end();
    }
    if let Some(indicator) = &ui.now.navigation.indicator {
        let two = !indicator.text2.is_empty();
        if two || !indicator.text1.is_empty() {
            end = indicator_y(ui) + BELOW + if two { auto_signal::C3.line_gap } else { 0.0 };
        }
    }
    end.min(LOWEST)
}
