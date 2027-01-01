//! GPS·NAVI·ROUTE·APN. 네 항목은 늘 같은 자리에 있고 켜진 것만 밝다. 꺼진 것은 어둡게 남는다.

use model::{ActiveCarrot, UiSnapshot};
use scene::{Painter, Point, Rect};

use crate::layout::Layout;
use crate::tokens::font::weight;
use crate::tokens::{device_status, link_status};
use crate::{Look, Phase, Shown, Ui, ease_in};

const COUNT: usize = 4;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Link {
    pub text: &'static str,
    pub is_on: bool,
    /// 이 칸에 올 수 있는 말. 가장 긴 말로 폭을 잡아 옆 글자가 움직이지 않는다
    forms: &'static [&'static str],
}

pub fn resolve(now: &UiSnapshot) -> [Link; COUNT] {
    let navigation = &now.navigation;
    let from_vehicle = navigation.source.eq_ignore_ascii_case("vNAVI");
    let vehicle = from_vehicle || navigation.vehicle_navi;
    let external = !navigation.source.is_empty() && !from_vehicle;
    let carrot = navigation.active_carrot;
    [
        Link { text: "GPS", is_on: now.gps_fix, forms: &["GPS"] },
        Link {
            text: if vehicle && !external { "vNAVI" } else { "NAVI" },
            is_on: external || vehicle,
            forms: &["NAVI", "vNAVI"],
        },
        Link { text: "ROUTE", is_on: navigation.route_active, forms: &["ROUTE"] },
        Link {
            text: if carrot == ActiveCarrot::Apm { "APM" } else { "APN" },
            is_on: carrot != ActiveCarrot::Off,
            forms: &["APN", "APM"],
        },
    ]
}

#[derive(Debug, Default)]
pub struct LinkStatus {
    links: [Phase; COUNT],
}

impl LinkStatus {
    pub fn draw(&mut self, ui: &Ui<'_>, layout: &Layout, p: &mut Painter<'_>) {
        if ui.is_c3() {
            self.draw_wide(ui, p);
        } else {
            draw_compact(ui, layout, p);
        }
    }

    fn draw_wide(&mut self, ui: &Ui<'_>, p: &mut Painter<'_>) {
        let t = link_status::C3;
        let links = resolve(ui.now);
        let widths = widths(ui, &links);
        let total = total(&widths);
        let mut x = (ui.width() - total) / 2.0;
        for ((link, width), phase) in links.iter().zip(widths).zip(&mut self.links) {
            draw_link(ui, link.text, x + width / 2.0, width, phase.follow(ui, link.is_on), p);
            x += width + t.gap;
        }
    }
}

fn widths(ui: &Ui<'_>, links: &[Link; COUNT]) -> [f32; COUNT] {
    let width = |form: &&str| ui.text_width(form, link_status::C3.size, weight::TEXT);
    links.map(|link| link.forms.iter().map(width).fold(0.0, f32::max))
}

fn total(widths: &[f32; COUNT]) -> f32 {
    widths.iter().sum::<f32>() + link_status::C3.gap * (COUNT - 1) as f32
}

/// C3 에서 네 항목의 기준선. 설정에서 기기 상태를 끄면 비게 된 첫 줄로 올라온다.
/// 값이 끊긴 것으로는 움직이지 않고, 좁은 화면에서는 시각과 부딪히므로 둘째 줄에 남는다.
fn wide_y(ui: &Ui<'_>) -> f32 {
    let is_free = ui.now.settings.show_device_state <= 0 && !ui.is_tight();
    if is_free { device_status::C3.y } else { link_status::C3.y }
}

/// C3 에서 네 항목이 쓰는 자리.
pub(crate) fn wide_area(ui: &Ui<'_>) -> Rect {
    let (t, width) = (link_status::C3, total(&widths(ui, &resolve(ui.now))));
    Rect::new((ui.width() - width) / 2.0, wide_y(ui) - t.size * 0.75, width, t.size)
}

fn draw_link(ui: &Ui<'_>, text: &str, center: f32, width: f32, shown: Shown, p: &mut Painter<'_>) {
    let (t, y) = (link_status::C3, wide_y(ui));
    if let Some(flow) = shown.flow.filter(|_| shown.on) {
        let at = Point::new(center, y - 17.0);
        let radius = width * 0.75 + link_status::c3::GLOW_PAD;
        p.glow(at, radius, link_status::c3::GLOW_Y, t.on, t.glow_alpha * (1.0 - ease_in(flow)));
    }
    if shown.k < 0.99 {
        ui.text(p, text, center, y, Look::text(t.size, t.off).centered());
    }
    if shown.k > 0.01 {
        ui.text(p, text, center, y, Look::text(t.size, t.on).centered().faded(shown.k));
    }
}

/// C4 둘째 줄에 남는 폭의 글자.
fn draw_compact(ui: &Ui<'_>, layout: &Layout, p: &mut Painter<'_>) {
    let t = link_status::C4;
    if let Some(line) = layout.compact_top.and_then(|top| top.line) {
        ui.text(p, &line.text, line.x, t.y, Look::text(t.size, t.on).within(line.max_width));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Room;
    use crate::ui::testing::{fonts, ui};
    use model::Device;

    fn link(at: usize, change: impl FnOnce(&mut UiSnapshot)) -> (&'static str, bool) {
        let mut now = UiSnapshot::default();
        change(&mut now);
        let link = resolve(&now)[at];
        (link.text, link.is_on)
    }

    #[test]
    fn an_external_navigation_wins_over_the_vehicle() {
        let navi = |source: &str, vehicle| {
            link(1, |now| {
                now.navigation.source = source.into();
                now.navigation.vehicle_navi = vehicle;
            })
        };
        assert_eq!(navi("", false), ("NAVI", false));
        assert_eq!(navi("", true), ("vNAVI", true));
        assert_eq!(navi("vNAVI", false), ("vNAVI", true));
        assert_eq!(navi("NAVI", true), ("NAVI", true));
    }

    #[test]
    fn carrot_links_keep_their_names() {
        let carrot = |active| link(3, |now| now.navigation.active_carrot = active);
        assert_eq!(carrot(ActiveCarrot::Off), ("APN", false));
        assert_eq!(carrot(ActiveCarrot::Apm), ("APM", true));
        assert_eq!(carrot(ActiveCarrot::Apn), ("APN", true));
        assert_eq!(link(0, |now| now.gps_fix = true), ("GPS", true));
        assert_eq!(link(2, |now| now.navigation.route_active = true), ("ROUTE", true));
    }

    #[test]
    fn the_row_moves_up_only_when_the_setting_frees_it() {
        let fonts = fonts();
        let y = |state, width| {
            let mut now = UiSnapshot::default();
            now.settings.show_device_state = state;
            wide_y(&ui(&now, Device::C3, 0.0, &fonts).within(Room { width, height: 1080.0 }))
        };
        assert_eq!([y(1, 2160.0), y(0, 2160.0)], [link_status::C3.y, device_status::C3.y]);
        assert_eq!(y(0, 1300.0), link_status::C3.y);
    }
}
