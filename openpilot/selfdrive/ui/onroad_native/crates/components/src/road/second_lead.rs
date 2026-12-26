//! 앞앞차. 주의가 아니라 정보이므로 늘 아이보리로 작게 그린다. C3 에만 있다.

use model::{Lead, UiSnapshot};
use scene::{Painter, Rect};

use super::RoadScene;
use super::car_frame::{Bottom, CarFrame, Fade, Inside};
use super::lead_box::{LeadPlace, meters_text, shadow};
use crate::tokens::font::weight;
use crate::tokens::{lead_box, second_lead::C3 as T};
use crate::{Hold, Look, Ui, point_at, state};

/// 카메라 높이 보정(m)
const LIFT: f32 = 1.16;
/// 앞차 아랫변과 이만큼은 떨어져야 거리를 적는다
const CLEAR_OF_LEAD: f32 = 64.0;

#[derive(Debug, Default)]
pub struct SecondLead {
    meters: Hold,
}

/// 앞차보다 확실히 멀리 있는 차만 앞앞차로 본다.
pub fn resolve(now: &UiSnapshot) -> Option<&Lead> {
    let second = now.road.second_lead.as_ref().filter(|lead| lead.distance > 2.0)?;
    let hidden = state::lead(now).is_some_and(|first| second.distance <= first.distance + T.min_gap);
    (!hidden).then_some(second)
}

fn place(scene: &RoadScene<'_>, lead: &Lead) -> Option<LeadPlace> {
    let z = point_at(&scene.road.path, lead.distance).z + LIFT;
    let side = |shift: f32| scene.projection.visible(lead.distance, shift - lead.lateral, z);
    let (left, right) = (side(-T.car_half)?, side(T.car_half)?);
    let middle = left.mix(right, 0.5);
    let half = ((right.x - left.x).abs() * 0.52).max(T.min_half);
    let top = middle.y - (half * 1.4).clamp(T.min_height, T.max_height);
    Some(LeadPlace { x: middle.x, y: middle.y, half, top })
}

fn frame(place: &LeadPlace) -> CarFrame {
    let common = &lead_box::C3;
    let height = (place.y - place.top).max(common.min_box_height);
    CarFrame {
        rect: Rect::new(place.x - place.half, place.y - height, place.half * 2.0, height),
        color: T.color,
        light: T.color,
        stroke: T.stroke,
        radius: T.radius,
        inside: Inside {
            color: T.color,
            stops: [(0.0, T.tint_near), (0.45, T.tint_mid), (1.0, 0.0), (1.0, 0.0)],
        },
        ink: Fade { near: T.stroke_bottom, mid: T.stroke_mid, mid_at: 0.55, far: T.stroke_top },
        halo: None,
        shadow: shadow(common),
        bottom: Bottom::Plain,
    }
}

/// 숫자는 테두리 위에 둔다. 앞차 윗변과 겹치면 그 위로 올린다.
fn text_top(top: f32, first: Option<LeadPlace>) -> f32 {
    let line = first.map_or(0.0, |first| first.top);
    let clashes = top - 70.0 < line + 12.0 && top + 4.0 > line - 12.0;
    if clashes { line - 72.0 } else { top - 64.0 }
}

impl SecondLead {
    pub fn draw(&mut self, ui: &Ui<'_>, scene: &mut RoadScene<'_>, p: &mut Painter<'_>) {
        let Some(lead) = resolve(ui.now).filter(|_| ui.is_c3()) else { return };
        let Some(place) = place(scene, lead) else { return };
        frame(&place).draw(p);

        let t = &lead_box::C3;
        let text = meters_text(self.meters.follow(ui, lead.distance, t.digit_interval, t.digit_jump));
        let width = ui.text_width(&text, T.size, weight::TEXT);
        let first = scene.lead.filter(|_| scene.lead_text.is_some());
        let rect = Rect::new(place.x - width / 2.0, text_top(place.top, first), width + 8.0, 60.0);
        let spot = scene.taken.claim(rect, 8.0, 210.0, scene.view.h - 280.0, -1.0);
        let clear = first.is_none_or(|first| first.y - place.y > CLEAR_OF_LEAD);
        if let Some(spot) = spot.filter(|_| clear) {
            let look = Look::text(T.size, T.color).centered();
            ui.text(p, &text, spot.x + width / 2.0, spot.y + 48.0, look);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn car(distance: f32) -> Option<Lead> {
        Some(Lead { distance, ..Lead::default() })
    }

    #[test]
    fn only_a_clearly_farther_car_is_shown() {
        let mut now = UiSnapshot::default();
        let mut shown = |first, second| {
            (now.road.lead, now.road.second_lead) = (first, second);
            resolve(&now).is_some()
        };
        assert!(shown(car(20.0), car(24.0)));
        assert!(!shown(car(20.0), car(23.0)));
        assert!(shown(None, car(24.0)));
        assert!(!shown(None, car(2.0)));
        assert!(!shown(car(20.0), None));
    }

    #[test]
    fn the_distance_avoids_the_first_cars_top_edge() {
        let first = Some(LeadPlace { top: 500.0, ..LeadPlace::default() });
        assert_eq!(text_top(560.0, first), 428.0);
        assert_eq!(text_top(400.0, first), 336.0);
        assert_eq!(text_top(560.0, None), 496.0);
    }
}
