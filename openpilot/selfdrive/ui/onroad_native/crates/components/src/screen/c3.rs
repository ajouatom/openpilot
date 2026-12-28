//! C3 2160 × 1080 전체 화면.

use arrayvec::ArrayVec;
use scene::{Painter, Rect, Scene};

use super::{Frame, road};
use crate::layout::{Layout, Memory};
use crate::tokens::lane_guide;
use crate::{Layer, Ui, drive, guide, road as on_road, safety, status};

#[derive(Default)]
pub(super) struct Parts {
    road: road::Parts,
    state_glow: drive::state_glow::StateGlow,
    side_light: safety::side_light::SideLight,
    carrot_mark: drive::carrot_mark::CarrotMark,
    device_status: status::device_status::DeviceStatus,
    link_status: status::link_status::LinkStatus,
    compute_badge: status::compute_badge::ComputeBadge,
    plot: status::plot::Plot,
    set_speed: drive::set_speed::SetSpeed,
    speed_reason: drive::speed_reason::SpeedReason,
    gap_bar: drive::gap_bar::GapBar,
    lane_mode: guide::lane_mode::LaneMode,
    lane_guide: guide::lane_guide::LaneGuide,
    turn_guide: guide::turn_guide::TurnGuide,
    speed_limit: guide::speed_limit::SpeedLimit,
    traffic_light: guide::traffic_light::TrafficLight,
}

type Areas = ArrayVec<Rect, 16>;

/// 알림 카드에 자리를 다 내준 것은 그리지 않는다
const GONE: f32 = 0.01;

/// 도로 그림을 덜어낼 글자 자리.
fn hud_areas(ui: &Ui<'_>, layout: &Layout) -> Areas {
    let mut areas = Areas::new();
    areas.extend(layout.speed.areas(ui));
    areas.extend(layout.plot.as_ref().map(|plot| plot.area));
    let dock = &layout.dock;
    if dock.count > 0 {
        // 길을 따라 옆으로 옮기는 것은 넣지 않는다. 자리가 바뀌면 덜어낼 그림을 매번 다시 만들어야 한다.
        let top = ui.foot() - lane_guide::C3.height - 4.0;
        areas.push(Rect::new((ui.width() - dock.width) / 2.0 - 6.0, top, dock.width + 12.0, 200.0));
    }
    let Some(block) = &layout.guide else { return areas };
    areas.extend(block.turn_area(ui));
    // 표지판 위 글자. 카메라 앞이거나 제한속도를 넘으면 나온다.
    if block.limit.is_some_and(|limit| limit.camera || ui.now.car.speed_kph > limit.kph as f32) {
        areas.push(Rect::new(block.sign.x - 74.0, block.base_y - 316.0, 148.0, 148.0));
    }
    areas
}

impl Parts {
    /// 화면의 크기가 바뀌었다. 옛 크기에서 잰 자리만 잊고 나머지 기억은 잇는다.
    pub fn forget_places(&mut self) {
        self.road.forget_places();
        self.traffic_light.forget_place();
    }

    pub fn draw(&mut self, ui: &Ui<'_>, frame: &Frame<'_>, memory: &mut Memory, scene: &mut Scene) {
        if !ui.now.drive.started {
            if frame.layers.has(Layer::Standby) {
                status::standby::draw(ui, &mut Painter::new(scene));
            }
            return;
        }
        self.plot.follow(ui);
        let mut layout = Layout::new(ui, memory);
        let has = |layer| frame.layers.has(layer) && layout.shown.has(layer);
        layout.light = self.traffic_light.area(ui, &layout);
        layout.road_top = guide::traffic_light::road_top(&layout);
        let projection = on_road::projection(ui, frame.eye(ui.device));
        // 클러스터 화면이 도로를 대신 보여주면 운전 정보만 남긴다.
        if !ui.now.shell.hide_road {
            self.road.draw_camera(ui, frame, &projection, &mut Painter::new(scene));
            let areas = if frame.layers.picked { Areas::new() } else { hud_areas(ui, &layout) };
            self.road.draw(ui, frame, &layout, projection, &areas, scene);
        } else {
            self.road.forget_road();
        }
        let p = &mut Painter::new(scene);
        // 빛은 글자 아래에 깔아 글자색이 물들지 않게 한다.
        let extra = 1.0 - layout.cards.full;
        if has(Layer::StateGlow) && extra > GONE {
            self.state_glow.draw(ui, &mut p.faded(extra));
        }
        if has(Layer::SideLight) && extra > GONE {
            self.side_light.draw(ui, &mut p.faded(extra));
        }
        if has(Layer::Alert) {
            safety::alert::draw_under(ui, &layout.cards, p);
        }
        self.draw_status(ui, frame, &layout, p);
        self.draw_guides(ui, frame, &layout, p);
        // 방향지시등 안내는 경고 뒤에서 내려온다.
        if has(Layer::AutoSignal) {
            safety::auto_signal::draw(ui, &memory.cards, p);
        }
        if has(Layer::Alert) {
            safety::alert::draw(ui, &memory.cards, p);
        }
    }

    /// 큰 카드가 뜨면 상태 줄이, 전체 화면 경고면 나머지도 비킨다.
    fn draw_status(&mut self, ui: &Ui<'_>, frame: &Frame<'_>, layout: &Layout, p: &mut Painter<'_>) {
        let has = |layer| frame.layers.has(layer) && layout.shown.has(layer);
        let (rows, extra) = (1.0 - layout.cards.above, 1.0 - layout.cards.full);
        // 좁은 화면에서는 큰 카드가 시각과 당근까지 덮는다.
        let corners = if ui.is_tight() { rows.min(extra) } else { extra };
        if corners > GONE {
            let p = &mut p.faded(corners);
            if has(Layer::Clock) {
                status::clock::draw(ui, p);
            }
            if has(Layer::CarrotMark) {
                self.carrot_mark.draw(ui, p);
            }
            if has(Layer::TirePressure) {
                status::tire_pressure::draw(ui, p);
            }
        }
        if rows > GONE {
            let p = &mut p.faded(rows);
            if has(Layer::DeviceStatus) {
                self.device_status.draw(ui, layout, p);
            }
            if has(Layer::LinkStatus) {
                self.link_status.draw(ui, layout, p);
            }
            if has(Layer::ComputeBadge) {
                self.compute_badge.draw(ui, layout, p);
            }
            if has(Layer::TirePressure) {
                status::battery::draw(ui, p);
            }
        }
        if has(Layer::Plot) {
            self.plot.draw(ui, layout, p);
        }
    }

    /// 속도 묶음과 차로, 신호등은 전체 화면 경고에서도 남는다.
    fn draw_guides(&mut self, ui: &Ui<'_>, frame: &Frame<'_>, layout: &Layout, p: &mut Painter<'_>) {
        let has = |layer| frame.layers.has(layer) && layout.shown.has(layer);
        let extra = 1.0 - layout.cards.full;
        // 낮은 화면에서는 큰 카드가 배지까지 내려온다.
        let badge = if ui.is_low() { extra.min(1.0 - layout.cards.above) } else { extra };
        if has(Layer::JunctionBadge) && badge > GONE {
            guide::junction_badge::draw(ui, layout, &mut p.faded(badge));
        }
        if has(Layer::DriverMonitor) {
            safety::driver_monitor::draw(ui, layout, p);
        }
        // 바뀐 순간의 빛이 옆의 글자를 덮지 않게 먼저 그린다.
        if has(Layer::SetSpeed) {
            self.set_speed.draw(ui, &layout.speed, p);
        }
        if has(Layer::Speed) {
            drive::speed::draw(ui, &layout.speed, p);
        }
        if has(Layer::SpeedReason) {
            self.speed_reason.draw(ui, &layout.speed, p);
        }
        if has(Layer::DriveMode) {
            drive::drive_mode::draw(ui, &layout.speed, p);
        }
        if has(Layer::GapBar) {
            self.gap_bar.draw(ui, &layout.speed, p);
        }
        // 길 위에 눕힌 것은 길을 따라 옆으로 옮긴다.
        let shift = self.road.guide_shift();
        if has(Layer::LaneMode) {
            self.lane_mode.draw(ui, layout, shift, p);
        }
        if has(Layer::LaneGuide) {
            self.lane_guide.draw(ui, layout, self.road.path_ink(), shift, p);
        }
        if has(Layer::TurnGuide) && extra > GONE {
            self.turn_guide.draw(ui, layout, &mut p.faded(extra));
        }
        if has(Layer::SpeedLimit) && extra > GONE {
            self.speed_limit.draw(ui, layout, &mut p.faded(extra));
        }
        if has(Layer::TrafficLight) {
            self.traffic_light.draw(ui, layout, p);
        }
    }
}
