//! C3 2160 × 1080 전체 화면.

use arrayvec::ArrayVec;
use scene::{Painter, Rect, Scene};

use super::{Frame, road};
use crate::layout::{Layout, SpeedMemory};
use crate::state::{TrafficSignal, is_full_alert};
use crate::tokens::font::weight;
use crate::tokens::{lane_guide, traffic_light, turn_guide};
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
    alert: safety::alert::Alert,
    auto_signal: safety::auto_signal::AutoSignal,
}

type Areas = ArrayVec<Rect, 16>;

/// 도로 그림을 덜어낼 글자 자리. `signal_stays`는 놓친 신호가 아직 화면에 남아 있는지다.
fn hud_areas(ui: &Ui<'_>, layout: &Layout, signal_stays: bool) -> Areas {
    let mut areas = Areas::new();
    if is_full_alert(ui.now) {
        areas.push(Rect::new(ui.width() / 2.0 - 700.0, 420.0, 1400.0, 250.0));
        return areas;
    }
    areas.extend(layout.speed.areas(ui));
    areas.extend(layout.plot.as_ref().map(|plot| plot.area));
    let dock = &layout.dock;
    if dock.count > 0 {
        // 길을 따라 옆으로 옮기는 것은 넣지 않는다. 자리가 바뀌면 덜어낼 그림을 매번 다시 만들어야 한다.
        let top = ui.height() - lane_guide::C3.height - 4.0;
        areas.push(Rect::new((ui.width() - dock.width) / 2.0 - 6.0, top, dock.width + 12.0, 200.0));
    }
    let Some(block) = &layout.guide else { return areas };
    if let Some(turn) = &block.turn {
        let road = ui.text_width(&turn.road, turn_guide::c3::ROAD_SIZE, weight::TEXT).min(turn.max_width);
        let glyph = if turn.turn > 0 { turn_guide::c3::GLYPH_GAP } else { 0.0 };
        let width = (turn.distance_w + glyph).max(road).max(turn.eta.w);
        areas.push(Rect::new(turn.right - width - 24.0, block.base_y - 276.0, width + 24.0, 460.0));
    }
    if signal_stays || TrafficSignal::of(&ui.now.navigation).is_some() {
        let (t, light) = (traffic_light::C3, block.light);
        areas.push(
            Rect::new(light.x - t.width / 2.0, light.y - t.height / 2.0, t.width, t.height).grown(10.0),
        );
    }
    // 표지판 위 글자. 카메라 앞이거나 제한속도를 넘으면 나온다.
    if block.limit.is_some_and(|limit| limit.camera || ui.now.car.speed_kph > limit.kph as f32) {
        areas.push(Rect::new(block.sign.x - 74.0, block.base_y - 240.0, 148.0, 72.0));
    }
    areas
}

impl Parts {
    pub fn draw(&mut self, ui: &Ui<'_>, frame: &Frame<'_>, speed: &mut SpeedMemory, scene: &mut Scene) {
        let has = |layer| frame.layers.has(layer);
        if !ui.now.drive.started {
            if has(Layer::Standby) {
                status::standby::draw(ui, &mut Painter::new(scene));
            }
            return;
        }
        self.plot.follow(ui);
        let layout = Layout::new(ui, speed);
        let projection = on_road::projection(ui, frame.eye(ui.device));
        // 클러스터 화면이 도로를 대신 보여주면 운전 정보만 남긴다.
        if !ui.now.shell.hide_road {
            self.road.draw_camera(ui, frame, &projection, &mut Painter::new(scene));
            let signal_stays = self.traffic_light.is_shown();
            let areas = if frame.layers.picked { Areas::new() } else { hud_areas(ui, &layout, signal_stays) };
            self.road.draw(ui, frame, &layout, projection, &areas, scene);
        } else {
            self.road.forget_road();
        }
        let p = &mut Painter::new(scene);
        if let Some(alert) = ui.now.drive.alert.as_ref().filter(|_| is_full_alert(ui.now)) {
            if has(Layer::Alert) {
                self.alert.forget();
                safety::alert::draw_full(ui, alert, p);
            }
            return;
        }

        // 빛은 글자 아래에 깔아 글자색이 물들지 않게 한다.
        if has(Layer::StateGlow) {
            self.state_glow.draw(ui, p);
        }
        if has(Layer::SideLight) {
            self.side_light.draw(ui, p);
        }
        self.draw_status(ui, frame, &layout, p);
        self.draw_guides(ui, frame, &layout, p);
        if has(Layer::Alert) {
            self.alert.draw_wide(ui, p);
        }
        if has(Layer::AutoSignal) {
            self.auto_signal.draw(ui, &layout, p);
        }
    }

    fn draw_status(&mut self, ui: &Ui<'_>, frame: &Frame<'_>, layout: &Layout, p: &mut Painter<'_>) {
        let has = |layer| frame.layers.has(layer);
        if has(Layer::Clock) {
            status::clock::draw(ui, p);
        }
        if has(Layer::CarrotMark) {
            self.carrot_mark.draw(ui, p);
        }
        if has(Layer::TirePressure) {
            status::tire_pressure::draw(ui, p);
        }
        if has(Layer::DeviceStatus) {
            self.device_status.draw(ui, layout, p);
        }
        if has(Layer::LinkStatus) {
            self.link_status.draw(ui, layout, p);
        }
        if has(Layer::ComputeBadge) {
            self.compute_badge.draw(ui, layout, p);
        }
        if has(Layer::Plot) {
            self.plot.draw(ui, layout, p);
        }
    }

    fn draw_guides(&mut self, ui: &Ui<'_>, frame: &Frame<'_>, layout: &Layout, p: &mut Painter<'_>) {
        let has = |layer| frame.layers.has(layer);
        if has(Layer::JunctionBadge) {
            guide::junction_badge::draw(ui, layout, p);
        }
        if has(Layer::DriverMonitor) {
            safety::driver_monitor::draw(ui, layout, p);
        }
        if has(Layer::Speed) {
            drive::speed::draw(ui, &layout.speed, p);
        }
        if has(Layer::SpeedReason) {
            self.speed_reason.draw(ui, &layout.speed, self.set_speed.swollen(), p);
        }
        // 커지는 동안 속도 이유 위에 온다.
        if has(Layer::SetSpeed) {
            self.set_speed.draw(ui, &layout.speed, p);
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
        if has(Layer::TurnGuide) {
            self.turn_guide.draw(ui, layout, p);
        }
        if has(Layer::SpeedLimit) {
            self.speed_limit.draw(ui, layout, p);
        }
        if has(Layer::TrafficLight) {
            self.traffic_light.draw(ui, layout, p);
        }
    }
}
