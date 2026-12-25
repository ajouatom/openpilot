//! 속도 이유. vturn, cam, eco, curve 처럼 설정속도와 다르게 달리는 까닭과 그 속도다.
//! 주행모드(연비·안전·일반·고속)와는 뜻이 달라 자리를 따로 둔다.

use core::fmt::Write;

use model::SpeedOverrideKind;
use scene::{Painter, Rgba};

use crate::layout::{Placed, Row, SpeedBlock, row};
use crate::{Look, Stay, Ui, round, tokens};

pub fn resolve(ui: &Ui<'_>) -> Option<(Row, Rgba)> {
    let t = tokens::speed_reason::get(ui.device);
    let navigation = &ui.now.navigation;
    let at = |label: &str, kph: f32| {
        let mut out = row([label]);
        let _ = write!(out, " {}", round(ui.speed(kph)));
        out
    };
    if let Some(reason) = &navigation.speed_override {
        let label = match (reason.label.trim(), reason.kind) {
            ("", SpeedOverrideKind::VehicleNavi) => "vNAVI",
            ("", SpeedOverrideKind::ExternalNavi) => "NAVI",
            ("", _) => "eco",
            (label, _) => label,
        };
        let text = reason.speed_kph.map_or_else(|| row([label]), |kph| at(label, kph));
        let slowing = reason.kind == SpeedOverrideKind::Slowdown;
        return Some((text, if slowing { t.caution } else { t.color }));
    }
    let kind = if navigation.curve_is_ramp { "ramp" } else { "curve" };
    navigation.curve_speed_kph.map(|kph| (at(kind, kph), t.caution))
}

#[derive(Debug, Default)]
pub struct SpeedReason {
    shown: Stay<Placed>,
}

impl SpeedReason {
    /// `covered`는 바뀐 설정속도가 커지며 이 자리를 덮은 정도 0 ~ 1 이다.
    pub fn draw(&mut self, ui: &Ui<'_>, block: &SpeedBlock, covered: f32, p: &mut Painter<'_>) {
        let Some((reason, shown)) = self.shown.follow(ui, block.reason) else { return };
        // C4 에서는 방향지시등 안내가 이 자리를 쓰므로 사라지는 동안 겹치지 않게 바로 비운다.
        if !shown.on && !ui.is_c3() && ui.now.navigation.indicator.is_some() {
            return;
        }
        let look = Look::text(reason.size, reason.color).faded(shown.presence() * (1.0 - covered));
        ui.text(p, &reason.text, reason.x, reason.y, look);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ui::testing::{fonts, ui};
    use model::{Device, SpeedOverride, UiSnapshot};

    fn text(change: impl FnOnce(&mut model::Navigation)) -> Option<Row> {
        let mut now = UiSnapshot::default();
        change(&mut now.navigation);
        resolve(&ui(&now, Device::C3, 0.0, &fonts())).map(|(text, _)| text)
    }

    #[test]
    fn an_active_override_wins_over_the_curve() {
        let reason = |label: &str, kind| SpeedOverride { label: label.into(), speed_kph: Some(52.4), kind };
        assert_eq!(text(|_| ()), None);
        assert_eq!(text(|n| n.curve_speed_kph = Some(40.0)).unwrap().as_str(), "curve 40");
        assert_eq!(
            text(|n| {
                n.curve_speed_kph = Some(40.0);
                n.speed_override = Some(reason(" vturn ", SpeedOverrideKind::Slowdown));
            })
            .unwrap()
            .as_str(),
            "vturn 52"
        );
        assert_eq!(
            text(|n| n.speed_override = Some(reason("", SpeedOverrideKind::ExternalNavi))).unwrap().as_str(),
            "NAVI 52"
        );
    }
}
