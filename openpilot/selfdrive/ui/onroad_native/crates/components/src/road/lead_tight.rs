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
const LEAST_HALF: f32 = 84.0;
/// 박스 아래에 적는 숫자가 쓰는 높이
const DIGITS: f32 = 62.0;
/// 글자 옆으로 비키기 시작하는 높이의 폭
const EASE_IN: f32 = 40.0;
/// 숫자와 다른 글자 사이
const DIGITS_APART: f32 = 14.0;
/// 더 나은 자리가 비어도 이만큼 기다렸다가 옮긴다. 지금 자리가 막히면 바로 옮긴다(초)
const WAIT: f32 = 0.4;
const MOVE: f32 = 0.2;

/// 속도 묶음과 회전 안내·표지판 사이. 위 끝은 속도의 위 끝이다.
pub(super) fn between_words(ui: &Ui<'_>, scene: &RoadScene<'_>) -> Option<Rect> {
    let guide = scene.layout.guide.as_ref()?;
    let words = scene.layout.speed.words(ui);
    let end = guide.turn_area(ui).map_or(guide.sign.x - speed_limit::C3.radius, |turn| turn.x);
    let (x, end) = (words.right() + APART, end - APART);
    (end > x).then(|| from_screen(ui, Rect::new(x, words.y, end - x, ui.height() - words.y)))
}

/// 박스가 아래 글자의 높이까지 내려오면 속도 묶음과 회전 안내 사이로 들인다.
pub(super) fn beside_words(
    ui: &Ui<'_>,
    scene: &RoadScene<'_>,
    place: LeadPlace,
    ceiling: f32,
    t: &Tokens,
) -> LeadPlace {
    let top = from_screen(ui, scene.layout.speed.words(ui)).y;
    let low = share(place.y + DIGITS, top - EASE_IN, top);
    let room = between_words(ui, scene).filter(|room| room.w >= LEAST_HALF * 2.0);
    // 앞차가 글자 뒤에 있으면 글자 위에서 멈춘다. 그 위에도 자리가 없을 때만 옆으로 옮긴다.
    let above = spare::middle(ui, scene.layout);
    let has_above = ceiling + t.min_height + DIGITS + APART * 2.0 <= top
        && (above.x + LEAST_HALF..above.right() - LEAST_HALF).contains(&place.x);
    if let Some(room) = room
        && (!has_above || (room.x..room.right()).contains(&place.x))
    {
        let (left, right) = (room.x, room.right());
        let x0 = bound(place.x - place.half, left, right - LEAST_HALF * 2.0);
        let x1 = bound(place.x + place.half, x0 + LEAST_HALF * 2.0, right);
        return place.mix(LeadPlace { x: (x0 + x1) / 2.0, half: (x1 - x0) / 2.0, ..place }, low);
    }
    fit_between(place, ceiling, top - APART, t)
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
            let digits = digits.grown(DIGITS_APART);
            digits.y >= screen.y
                && digits.bottom() <= screen.bottom()
                && !words.iter().any(|area| from_screen(ui, *area).overlaps(&digits))
        };
        let spot = [Spot::Below, Spot::Above].into_iter().find(is_free).unwrap_or(Spot::Inside);
        let stays = self.spot.value().is_some_and(|last| is_free(&last));
        let now = self.spot.follow(ui, spot, |_| if stays { WAIT } else { 0.0 }, MOVE);
        let [from, to] = [now.from, now.value].map(|spot| spot.baseline(place, size));
        Point::new(place.x, lerp(from, to, now.k))
    }
}
