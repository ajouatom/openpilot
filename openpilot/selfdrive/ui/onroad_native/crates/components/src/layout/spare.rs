//! 기기보다 좁거나 낮은 화면에서 무엇을 남길지 고른다.
//!
//! 먼저 보여야 하는 것부터 자리를 주고, 앞의 것과 부딪히거나 화면을 벗어나는 것은 뺀다.
//! 자리는 가장 긴 값으로 잰다. 값이 바뀌는 동안 나타났다 사라지는 것이 없다.

use arrayvec::ArrayVec;
use model::MonitorState;
use scene::Rect;

use super::plot_block::C3 as PLOT;
use super::{GuideBlock, LaneDock, Layout, SpeedBlock};
use crate::layout::CarrotCorner;
use crate::screen::road::farthest_shift;
use crate::tokens::font::weight;
use crate::tokens::{
    driver_monitor, junction_badge, lane_guide, lane_mode, layout, speed_limit, tire_pressure, traffic_light,
};
use crate::{Layer, Layers, Ui, safety, status};

/// 글자끼리 띄우는 폭
const GAP: f32 = 8.0;
/// 앞차와 길이 보이도록 가운데로 남겨 두는 반폭
const ROAD_HALF: f32 = 220.0;
/// 분기 배지의 글자가 기준선에서 올라오는 비율
const CAP: f32 = 0.75;

pub(super) fn junction_width(ui: &Ui<'_>) -> f32 {
    let room = ui.width() / 2.0 - ROAD_HALF - GAP - layout::c3::PAD_X;
    let most = junction_badge::C3.max_width;
    if ui.is_tight() { most.min(room) } else { most }
}

/// 자리가 있는 것들. 속도·설정속도·차간·기어·제한속도·회전 안내·신호등·앞차·경고는 빼지 않는다.
pub(super) fn shown(ui: &Ui<'_>, speed: &SpeedBlock, dock: &LaneDock, guide: Option<&GuideBlock>) -> Layers {
    let (Some(guide), true) = (guide, ui.is_tight()) else { return Layers::default() };
    let height = ui.foot();
    let centered = |half: f32, y: f32, h: f32| centered(ui, half, y, h);
    let row = |right: f32| {
        let size = speed.mode.size;
        Rect::new(speed.gear.x, speed.gear.y - size * CAP, right - speed.gear.x, size)
    };

    let light = traffic_light::C3;
    let mut taken = vec![
        speed.reserved(ui),
        row(speed.mode.right()),
        sign_area(guide),
        centered(light.width / 2.0, ui.rows_end() + light.gap, light.height),
    ];
    taken.extend(guide.turn_area(ui).map(|area| match dock.count {
        0 => area,
        // 차로 안내가 있으면 길 이름까지만 적는다.
        _ => Rect { h: height - lane_guide::C3.height - GAP - area.y, ..area },
    }));

    let monitor = speed.monitor.map(|place| {
        let t = driver_monitor::c3::WORD_SIZE;
        let words = [MonitorState::Searching, MonitorState::EyesUnknown, MonitorState::Wheel];
        let word = |state| ui.text_width(safety::driver_monitor::word(state), t, weight::TEXT);
        let word = words.into_iter().map(word).fold(0.0, f32::max);
        let left = place.x - place.radius;
        let right = place.x + place.radius + driver_monitor::c3::WORD_GAP + word;
        Rect::new(left, place.y - place.radius, right - left, place.radius * 2.0)
    });
    let links = (!ui.is_low()).then(|| status::link_status::wide_area(ui));
    let road = centered(ROAD_HALF, PLOT.y, height);

    // 뒤에 있는 것이 먼저 빠진다.
    let wishes = [
        (Layer::LaneGuide, lane_area(ui, dock)),
        (Layer::DriverMonitor, monitor),
        (Layer::LaneMode, Some(mode_area(ui, dock))),
        (Layer::CarrotMark, Some(corner_area(ui))),
        (Layer::JunctionBadge, Some(junction_area(ui))),
        (Layer::Clock, status::clock::wide_area(ui)),
        (Layer::LinkStatus, links),
        (Layer::Plot, Some(PLOT).filter(|plot| !plot.overlaps(&road))),
    ];
    let edge = Rect::new(0.0, 0.0, ui.width(), height);
    let inside = |rect: &Rect| rect.x >= edge.x && rect.right() <= edge.right() && rect.y >= 0.0;
    let mut shown = Layers::default();
    if ui.is_low() {
        // 그 줄에는 신호등과 작은 카드가 온다.
        shown = shown.without([Layer::DeviceStatus]);
    }
    for (layer, rect) in wishes {
        match rect.filter(|rect| inside(rect) && !taken.iter().any(|other| other.grown(GAP).overlaps(rect))) {
            Some(rect) => taken.push(rect),
            None => shown = shown.without([layer]),
        }
    }
    if !shown.has(Layer::CarrotMark) {
        shown = shown.without([Layer::TirePressure]);
    }
    shown
}

/// 화면에 적힌 글자의 자리. 좁은 화면에서 앞차 숫자가 피한다.
pub(crate) fn words(ui: &Ui<'_>, layout: &Layout) -> ArrayVec<Rect, 24> {
    let shown = |layer, area: Option<Rect>| area.filter(|_| layout.shown.has(layer));
    let has_badge = !ui.now.navigation.junction.is_empty();
    let mut words: ArrayVec<Rect, 24> = layout.speed.areas(ui).into_iter().collect();
    words.extend(layout.cards.rects.iter().copied());
    let guide = layout.guide.as_ref();
    let rows = Rect::new(0.0, 0.0, ui.width(), ui.rows_end());
    let rest = [
        guide.map(sign_area),
        guide.and_then(|guide| guide.turn_area(ui)),
        layout.light,
        shown(Layer::LaneGuide, lane_area(ui, &layout.dock)),
        shown(Layer::LaneMode, Some(mode_area(ui, &layout.dock))),
        shown(Layer::CarrotMark, Some(corner_area(ui))),
        shown(Layer::JunctionBadge, Some(junction_area(ui)).filter(|_| has_badge)),
        shown(Layer::Clock, status::clock::wide_area(ui)),
        Some(rows).filter(|_| !ui.is_low()),
    ];
    words.extend(rest.into_iter().flatten());
    words
}

/// 위쪽 글자와 분기 배지 사이로 도로만 보이는 폭.
pub(crate) fn middle(ui: &Ui<'_>, layout: &Layout) -> Rect {
    let clock = status::clock::wide_area(ui).filter(|_| layout.shown.has(Layer::Clock));
    let badge = Some(junction_area(ui)).filter(|_| !ui.now.navigation.junction.is_empty());
    let left = [clock, badge].into_iter().flatten().map(|area| area.right()).fold(0.0, f32::max);
    Rect::new(left, 0.0, corner_area(ui).x - left, ui.height())
}

fn centered(ui: &Ui<'_>, half: f32, y: f32, h: f32) -> Rect {
    Rect::new(ui.width() / 2.0 - half, y, half * 2.0, h)
}

fn sign_area(guide: &GuideBlock) -> Rect {
    let radius = speed_limit::C3.radius;
    let height = 240.0 + speed_limit::c3::OVER_RISE;
    Rect::new(guide.sign.x - radius, guide.base_y - height, radius * 2.0, height)
}

fn lane_area(ui: &Ui<'_>, dock: &LaneDock) -> Option<Rect> {
    let height = lane_guide::C3.height;
    (dock.count > 0).then(|| centered(ui, dock.width / 2.0 + farthest_shift(ui), ui.foot() - height, height))
}

fn mode_area(ui: &Ui<'_>, dock: &LaneDock) -> Rect {
    let size = lane_mode::C3.size;
    let width = ui.text_width("lanemode", size, weight::VALUE);
    centered(ui, width / 2.0 + farthest_shift(ui), dock.label_y - size * CAP, size)
}

fn corner_area(ui: &Ui<'_>) -> Rect {
    let corner = CarrotCorner::new(ui);
    let pressure = if corner.has_pressure { tire_pressure::C3.left_reserve } else { 0.0 };
    let left = corner.left_edge.min(corner.x - pressure);
    Rect::new(left, layout::c3::PAD_Y, ui.width() - layout::c3::PAD_X - left, 124.0)
}

fn junction_area(ui: &Ui<'_>) -> Rect {
    let t = junction_badge::C3;
    let y = ui.foot() - layout::c3::BOTTOM - t.lift - t.size * CAP;
    Rect::new(layout::c3::PAD_X, y, junction_width(ui), t.size)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Room;
    use crate::layout::{Layout, Memory};
    use crate::ui::testing::{fonts, ui};
    use model::{Device, LaneGuide, SpeedLimits, TurnGuide, UiSnapshot};

    /// 모든 것이 켜진 주행.
    fn busy(turning: bool, lanes: usize) -> UiSnapshot {
        let mut now = UiSnapshot::default();
        now.drive.started = true;
        now.car.gap = Some(3);
        now.car.speed_kph = 108.0;
        now.settings.show_date_time = 1;
        now.monitor.state = MonitorState::EyesUnknown;
        now.navigation.junction = "서울방향 북부간선도로 1.2km".into();
        now.navigation.speed_limits = SpeedLimits { road_kph: 100.0, ..SpeedLimits::default() };
        now.navigation.turn = turning.then(|| TurnGuide {
            turn: 2,
            turn_distance: 1230.0,
            main_text: "서울방향 북부간선도로".into(),
            goal_seconds: 1500.0,
            goal_distance: 12_300.0,
            ..TurnGuide::default()
        });
        let list = || (0..lanes).map(|_| 16).collect();
        now.navigation.lanes =
            (lanes > 0).then(|| LaneGuide { count: lanes as u8, turns: list(), open: list(), flags: list() });
        now
    }

    #[test]
    fn the_device_shows_everything() {
        let (fonts, now) = (fonts(), busy(true, 4));
        for (device, open) in [(Device::C3, false), (Device::C3, true), (Device::C4, false)] {
            let ui = ui(&now, device, 0.0, &fonts).beside_sidebar(open);
            assert_eq!(Layout::new(&ui, &mut Memory::default()).shown, Layers::default());
        }
    }

    #[test]
    fn the_turn_guide_stays_clear_of_the_speed_and_the_sign() {
        let fonts = fonts();
        for (width, height) in [(1300.0, 620.0), (1300.0, 650.0), (1300.0, 2333.0), (2133.0, 1000.0)] {
            for lanes in [0, 4] {
                let now = busy(true, lanes);
                let ui = ui(&now, Device::C3, 0.0, &fonts).within(Room { width, height });
                let layout = Layout::new(&ui, &mut Memory::default());
                let guide = layout.guide.as_ref().unwrap();
                let turn = guide.turn_area(&ui).unwrap();
                assert!(!turn.overlaps(&layout.speed.reserved(&ui)), "{width} {height}: {turn:?}");
                assert!(turn.right() < guide.sign.x - speed_limit::C3.radius);
                assert!(guide.turn.as_ref().unwrap().scale > 0.4, "{width} {height}");
                assert_eq!(layout.shown.has(Layer::LaneGuide), lanes > 0, "{width} {height}");
            }
        }
    }

    #[test]
    fn a_small_room_keeps_less_and_a_changing_number_changes_nothing() {
        let fonts = fonts();
        let shown = |now: &UiSnapshot, width, height| {
            let ui = ui(now, Device::C3, 0.0, &fonts).within(Room { width, height });
            Layout::new(&ui, &mut Memory::default()).shown
        };
        let mut now = busy(false, 0);
        let low = shown(&now, 1300.0, 650.0);
        assert!(!low.has(Layer::Plot) && !low.has(Layer::LinkStatus));
        assert!(low.has(Layer::Clock) && low.has(Layer::CarrotMark) && low.has(Layer::Speed));
        for (kph, state) in
            [(7.0, MonitorState::Tracking), (99.0, MonitorState::Searching), (131.0, MonitorState::Wheel)]
        {
            (now.car.speed_kph, now.monitor.state) = (kph, state);
            assert_eq!(shown(&now, 1300.0, 650.0), low, "{kph} {state:?}");
        }
        assert_eq!(shown(&now, 2338.0, 1080.0), Layers::default());
    }
}
