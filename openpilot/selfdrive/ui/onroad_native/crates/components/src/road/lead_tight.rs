//! 기기보다 좁은 화면에서 앞차 박스와 거리 숫자의 자리. 둘 다 속도·표지판·카드에 닿지 않는다.

use scene::{Point, Rect};

use super::RoadScene;
use super::lead_place::{LeadPlace, bound, fit_between};
use crate::layout::spare;
use crate::screen::road::from_screen;
use crate::tokens::lead_box::{Tokens, c3};
use crate::tokens::{metric, speed_limit};
use crate::{Settle, Ui, lerp, share};

/// 박스와 다른 글자 사이
const APART: f32 = 12.0;
/// 숫자를 안에 담을 수 있는 가장 좁은 박스의 반폭
const LEAST_HALF: f32 = 92.0;
/// 박스 아래에 적는 숫자가 쓰는 높이
const DIGITS: f32 = 62.0;
/// 글자 옆으로 비키기 시작하는 높이의 폭
const EASE_IN: f32 = 40.0;
/// 숫자를 옮기기 전에 기다리는 시간과 옮기는 시간(초)
const WAIT: f32 = 0.15;
const MOVE: f32 = 0.25;

/// 박스가 아래 글자의 높이까지 내려오면 속도 묶음과 회전 안내 사이로 들인다.
pub(super) fn beside_words(
    ui: &Ui<'_>,
    scene: &RoadScene<'_>,
    place: LeadPlace,
    ceiling: f32,
    t: &Tokens,
) -> LeadPlace {
    let Some(guide) = &scene.layout.guide else { return place };
    let words = scene.layout.speed.words(ui);
    let end = guide.turn_area(ui).map_or(guide.sign.x - speed_limit::C3.radius, |turn| turn.x);
    let room = from_screen(ui, Rect::new(words.right(), words.y, end - words.right(), 0.0));
    let (left, right) = (room.x + APART, room.right() - APART);
    let low = share(place.y + DIGITS, room.y - EASE_IN, room.y);
    if (left..right).contains(&place.x) && right - left >= LEAST_HALF * 2.0 {
        let x0 = bound(place.x - place.half, left, right - LEAST_HALF * 2.0);
        let x1 = bound(place.x + place.half, x0 + LEAST_HALF * 2.0, right);
        return place.mix(LeadPlace { x: (x0 + x1) / 2.0, half: (x1 - x0) / 2.0, ..place }, low);
    }
    // 앞차가 글자 뒤에 있으면 글자 위에서 멈춘다.
    fit_between(place, ceiling, room.y - APART, t)
}

/// 숫자가 놓이는 자리. 테두리 위에는 적지 않는다.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Spot {
    Below,
    Above,
    Inside,
}

impl Spot {
    fn baseline(self, place: &LeadPlace, size: f32) -> f32 {
        match self {
            Self::Below => place.y + APART + size * metric::CAP_RATIO,
            Self::Above => place.top - APART,
            Self::Inside => place.y - c3::DIGIT_INSIDE_RISE,
        }
    }
}

/// 숫자의 자리. 빈 곳이 바뀌면 잠깐 기다렸다가 옮긴다.
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct DigitSpot {
    spot: Settle<Spot>,
}

impl DigitSpot {
    /// 박스 아래, 위, 안의 차례로 다른 글자와 겹치지 않는 자리를 고른다.
    pub fn follow(
        &mut self,
        ui: &Ui<'_>,
        scene: &RoadScene<'_>,
        place: &LeadPlace,
        [size, width]: [f32; 2],
    ) -> Point {
        let words = spare::words(ui, scene.layout);
        let screen = from_screen(ui, Rect::new(0.0, 0.0, ui.width(), ui.foot()));
        let is_free = |spot: &Spot| {
            let cap = size * metric::CAP_RATIO;
            let digits = Rect::new(place.x - width / 2.0, spot.baseline(place, size) - cap, width, cap);
            let digits = digits.grown(APART / 2.0);
            digits.y >= screen.y
                && digits.bottom() <= screen.bottom()
                && !words.iter().any(|area| from_screen(ui, *area).overlaps(&digits))
        };
        let spot = [Spot::Below, Spot::Above].into_iter().find(is_free).unwrap_or(Spot::Inside);
        let now = self.spot.follow(ui, spot, |_| WAIT, MOVE);
        let [from, to] = [now.from, now.value].map(|spot| spot.baseline(place, size));
        Point::new(place.x, lerp(from, to, now.k))
    }
}
