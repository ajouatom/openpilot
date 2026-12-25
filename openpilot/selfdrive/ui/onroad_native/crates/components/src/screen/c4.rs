//! C4 536 × 240 전체 화면. 왼쪽 476 은 도로와 글자, 오른쪽 60 은 기존 UI 와 같은 열이다.

use arrayvec::ArrayVec;
use scene::{Painter, Rect, Scene};

use super::{Frame, road};
use crate::layout::{Layout, SpeedMemory};
use crate::state::is_full_alert;
use crate::tokens::auto_signal;
use crate::tokens::font::weight;
use crate::{Layer, Ui, drive, guide, road as on_road, safety, status};

#[derive(Default)]
pub(super) struct Parts {
    road: road::Parts,
    /// 지난 화면의 앞차 자리. 주행 상태 문구가 덮을 자리를 미리 비우는 데 쓴다
    lead: Option<on_road::lead_box::LeadPlace>,
    side_light: safety::side_light::SideLight,
    carrot_mark: drive::carrot_mark::CarrotMark,
    device_status: status::device_status::DeviceStatus,
    link_status: status::link_status::LinkStatus,
    compute_badge: status::compute_badge::ComputeBadge,
    plot: status::plot::Plot,
    speed_limit: guide::speed_limit::SpeedLimit,
    set_speed: drive::set_speed::SetSpeed,
    speed_reason: drive::speed_reason::SpeedReason,
    gap_bar: drive::gap_bar::GapBar,
    auto_signal: safety::auto_signal::AutoSignal,
    turn_guide: guide::turn_guide::TurnGuide,
    pub side_column: status::side_column::SideColumn,
}

/// `ShowModelView`: 영상과 도로 표시를 그릴지. `mici/onroad/augmented_road_view.py` `_road_view_mode`
fn view_parts(mode: i32) -> (bool, bool) {
    (matches!(mode, 0 | 1), matches!(mode, 0 | 2))
}

type Areas = ArrayVec<Rect, 12>;

/// 도로 그림을 덜어낼 글자 자리.
fn hud_areas(ui: &Ui<'_>, layout: &Layout, lead: Option<&on_road::lead_box::LeadPlace>) -> Areas {
    let (width, height) = (ui.width(), ui.height());
    let mut areas = Areas::new();
    if is_full_alert(ui.now) {
        areas.push(Rect::new(20.0, 66.0, width - 40.0, 126.0));
        return areas;
    }
    if ui.now.drive.alert.is_some() {
        return areas;
    }
    // 디버그 그래프는 넣지 않는다. 가까운 앞차 박스와 겹치면 박스까지 옅어진다.
    areas.extend(layout.speed.areas(ui));
    let navigation = &ui.now.navigation;
    if navigation.turn.as_ref().is_some_and(|turn| turn.turn_distance > 0.0) {
        areas.push(Rect::new(width - 140.0, height - 104.0, 180.0, 150.0));
    }
    let centered = |text: &str, x: f32, y: f32, size: f32, more: f32| {
        let w = ui.text_width(text, size, weight::VALUE) + 16.0;
        Rect::new(x - w / 2.0, y - size, w, size * 1.2 + more)
    };
    if let Some(indicator) = navigation.indicator.as_ref().filter(|indicator| !indicator.text1.is_empty()) {
        let t = auto_signal::C4;
        let more = if indicator.text2.is_empty() { 0.0 } else { t.line_gap };
        areas.push(centered(&indicator.text1, auto_signal::c4::X, layout.top_text.indicator_y, t.size, more));
    }
    if let Some((text, _)) = on_road::phase_label::resolve(ui) {
        let x = on_road::phase_label::center_x(ui, lead);
        areas.push(centered(
            text,
            x,
            crate::tokens::phase_label::c4::Y,
            crate::tokens::phase_label::C4.size,
            0.0,
        ));
    }
    areas
}

impl Parts {
    pub fn draw(&mut self, ui: &Ui<'_>, frame: &Frame<'_>, speed: &mut SpeedMemory, scene: &mut Scene) {
        let has = |layer| frame.layers.has(layer);
        if ui.now.drive.started {
            self.draw_body(ui, frame, speed, scene);
        } else if has(Layer::Standby) {
            status::standby::draw(ui, &mut Painter::new(scene));
        }
        if has(Layer::SideColumn) {
            self.side_column.draw(ui, &mut Painter::new(scene));
        }
    }

    fn draw_body(&mut self, ui: &Ui<'_>, frame: &Frame<'_>, speed: &mut SpeedMemory, scene: &mut Scene) {
        let has = |layer| frame.layers.has(layer);
        self.plot.follow(ui);
        let layout = Layout::new(ui, speed);
        let projection = on_road::projection(ui, frame.eye(ui.device));
        self.lead = if ui.now.shell.hide_road {
            None
        } else {
            let (with_video, with_road) = view_parts(ui.now.settings.show_model_view);
            if with_video {
                self.road.draw_camera(ui, frame, &projection, &mut Painter::new(scene));
            }
            let areas =
                if frame.layers.picked { Areas::new() } else { hud_areas(ui, &layout, self.lead.as_ref()) };
            let road = with_road.then(|| self.road.draw(ui, frame, &layout, projection, &areas, scene));
            road.flatten()
        };
        let p = &mut Painter::new(scene);
        let alert = ui.now.drive.alert.as_ref();
        if let Some(alert) = alert.filter(|_| is_full_alert(ui.now)) {
            if has(Layer::Alert) {
                safety::alert::draw_full(ui, alert, p);
            }
            return;
        }
        if has(Layer::SideLight) {
            self.side_light.draw(ui, p);
        }
        if has(Layer::CarrotMark) {
            self.carrot_mark.draw(ui, p);
        }
        if has(Layer::Clock) {
            status::clock::draw(ui, p);
        }
        if has(Layer::DeviceStatus) {
            self.device_status.draw(ui, &layout, p);
        }
        if has(Layer::ComputeBadge) {
            self.compute_badge.draw(ui, &layout, p);
        }
        if has(Layer::LinkStatus) {
            self.link_status.draw(ui, &layout, p);
        }
        // 좁은 화면이라 경고가 뜨면 나머지 글자가 자리를 내준다.
        match alert {
            Some(alert) if has(Layer::Alert) => safety::alert::draw_compact(ui, alert, p),
            Some(_) => {}
            None => self.draw_guides(ui, frame, &layout, p),
        }
    }

    fn draw_guides(&mut self, ui: &Ui<'_>, frame: &Frame<'_>, layout: &Layout, p: &mut Painter<'_>) {
        let has = |layer| frame.layers.has(layer);
        if has(Layer::Plot) {
            self.plot.draw(ui, layout, p);
        }
        if has(Layer::SpeedLimit) {
            self.speed_limit.draw(ui, layout, p);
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
        if has(Layer::AutoSignal) {
            self.auto_signal.draw(ui, layout, p);
        }
        if has(Layer::PhaseLabel) {
            on_road::phase_label::draw_on_screen(ui, self.lead.as_ref(), p);
        }
        if has(Layer::DriverMonitor) {
            safety::driver_monitor::draw(ui, layout, p);
        }
        if has(Layer::TurnGuide) {
            self.turn_guide.draw(ui, layout, p);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Layers;
    use crate::road::Eye;
    use crate::screen::Screen;
    use crate::ui::testing::fonts;
    use model::{Device, Line, Point3, UiSnapshot};

    #[test]
    fn the_view_setting_drops_the_video_or_the_road() {
        let fonts = fonts();
        let mut now = UiSnapshot::default();
        now.drive.started = true;
        let line: Line = (0..33).map(|i| Point3 { x: i as f32 * 3.0, y: 0.0, z: 1.2 }).collect();
        now.road.path = line;
        let mut drawn = |mode| {
            now.settings.show_model_view = mode;
            let mut scene = Scene::default();
            let frame =
                Frame { snapshot: &now, time: 1.0, video: Some(Eye::Road), layers: Layers::default() };
            Screen::new(Device::C4, "ko").compose(frame, &fonts, &mut scene);
            (scene.camera.is_some(), scene.vertices.len())
        };
        let [both, video, road, none] = [0, 1, 2, 3].map(&mut drawn);
        assert_eq!([both.0, video.0, road.0, none.0], [true, true, false, false]);
        assert!(both.1 > video.1 && road.1 > none.1, "{both:?} {video:?} {road:?} {none:?}");
    }
}
