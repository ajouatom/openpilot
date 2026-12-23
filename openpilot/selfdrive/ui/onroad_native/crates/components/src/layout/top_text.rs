//! 위쪽 가운데 글자(상태 줄 · 경고 · 자동 방향지시등 안내)가 끝나는 높이.

use model::AlertSize;

use crate::Ui;
use crate::tokens::{alert, auto_signal};

/// 자동 방향지시등 안내의 기준선. 경고가 있으면 그 아래로 내려간다.
pub fn indicator_y(ui: &Ui<'_>) -> f32 {
    match ui.now.drive.alert.as_ref().filter(|_| ui.is_c3()) {
        None => auto_signal::get(ui.device).y,
        Some(alert) if alert.size == AlertSize::Mid => auto_signal::c3::Y_UNDER_TWO_LINES,
        Some(_) => auto_signal::c3::Y_UNDER_ALERT,
    }
}

const STATUS_ROW_END: f32 = 214.0;
const BELOW: f32 = 30.0;
const LOWEST: f32 = 580.0;

/// C3 에서 앞차 박스가 올라갈 수 있는 가장 높은 자리.
pub fn top_text_end(ui: &Ui<'_>) -> f32 {
    let mut end = STATUS_ROW_END;
    if let Some(shown) = &ui.now.drive.alert {
        end = BELOW + if shown.size == AlertSize::Mid { alert::c3::SUB_Y } else { alert::c3::TITLE_Y };
    }
    if let Some(indicator) = &ui.now.navigation.indicator {
        let two = !indicator.text2.is_empty();
        if two || !indicator.text1.is_empty() {
            end = indicator_y(ui) + BELOW + if two { auto_signal::C3.line_gap } else { 0.0 };
        }
    }
    end.min(LOWEST)
}
