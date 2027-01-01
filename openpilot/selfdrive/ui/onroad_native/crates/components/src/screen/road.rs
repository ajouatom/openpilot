//! 도로 위 그림. 아래에서 위로 이 순서로만 쌓는다.
//!
//! 도로 경계 · 차선 · 경로 · 커브 벽 · 타이어 궤적 → BSD → 정지 콘 → 주행 방식 빛 → 끼어들 차의 길 → 앞차
//! → 주행 상태 문구 → 레이더 → TF → 앞앞차 → 쏠림 눈금.
//! 글자끼리는 먼저 그린 쪽이 자리를 갖는다.

use scene::{Painter, Point, Rect, Rgba, RoadProjection, Scene, Transform};

use super::Frame;
use crate::guide::lane_mode::GuideLight;
use crate::layout::Layout;
use crate::road::{self, Framing, PathSurface, RoadScene};
use crate::safety::blindspot::Blindspot;
use crate::state;
use crate::status::battery;
use crate::tokens::{path, road_layer};
use crate::{Layer, Linger, Phase, Taken, Ui};

#[derive(Default)]
pub(super) struct Parts {
    driving: Phase,
    tint: road::TintMemory,
    leaving: Linger,
    reach: road::Reach,
    edge: road::road_edge::RoadEdge,
    lanes: road::lane_line::LaneLine,
    curve: road::curve_wall::CurveWall,
    tires: road::tire_trajectory::TireTrajectory,
    blindspot: Blindspot,
    guide: GuideLight,
    cut_in: road::cut_in::CutInPath,
    lead: road::lead_box::LeadBox,
    phase_label: road::phase_label::PhaseLabel,
    follow: road::follow_line::FollowLine,
    second_lead: road::second_lead::SecondLead,
    shift: Shift,
    /// 지금 길 색. 길을 그리지 않았으면 `None`
    ink: Option<Rgba>,
}

/// 차선을 다 옮긴 뒤에도 이어 두는 시간과 바뀌는 데 걸리는 시간(초)
const LEAVE_HOLD: f32 = 1.0;
const LEAVE_FADE: f32 = 0.35;
/// 화면 아래 글자가 놓이는 높이. 바닥에서 잰다
const TEXT_RISE: f32 = 130.0;
/// 글자가 길을 따라 옮기는 한계
const FARTHEST_SHIFT: f32 = 80.0;

/// 이 화면에서 글자가 길을 따라 옮기는 한계.
pub(crate) fn farthest_shift(ui: &Ui<'_>) -> f32 {
    ui.across(FARTHEST_SHIFT)
}

/// 화면 아래 글자 높이에서 길 한가운데가 화면 가운데를 벗어난 만큼(화면 px).
fn road_shift(ui: &Ui<'_>, scene: &RoadScene<'_>) -> f32 {
    let near = [3.4, 5.0].map(|x| scene.on_path(x, 0.0, 0.0));
    let ([Some(a), Some(b)], true) = (near, scene.road.path.len() >= 2) else { return 0.0 };
    if (a.y - b.y).abs() < 1.0 {
        return 0.0;
    }
    let (middle, zoom) = (ui.height() / 2.0, road::zoom(ui.device));
    let y = middle + (ui.foot() - TEXT_RISE - middle) / zoom;
    let x = a.x + (a.y - y) * (b.x - a.x) / (a.y - b.y);
    ((x - ui.width() / 2.0) * zoom).clamp(-farthest_shift(ui), farthest_shift(ui))
}

/// [`road_shift`]의 기억. 잔떨림은 따라가지 않는다.
#[derive(Clone, Copy, Debug, Default)]
struct Shift {
    last: Option<(f64, f32)>,
}

impl Shift {
    fn follow(&mut self, time: f64, want: f32) {
        let value = match self.last {
            Some((last, value)) if time == last => value,
            Some((last, value)) if (0.0..=0.35).contains(&(time - last)) => {
                let off = want - value;
                value + (off - off.clamp(-4.0, 4.0)) * 0.12
            }
            _ => want,
        };
        self.last = Some((time, value));
    }
}

/// 도로 좌표계는 화면보다 조금 작다. 화면 가운데를 기준으로 키워 가장자리까지 채운다.
fn zoomed(ui: &Ui<'_>) -> Transform {
    let screen = Rect::new(0.0, 0.0, ui.width(), ui.height());
    Transform::around(screen.center(), road::zoom(ui.device))
}

impl Parts {
    /// 화면 아래 글자가 길을 따라 옮길 거리(화면 px).
    pub fn guide_shift(&self) -> f32 {
        self.shift.last.map_or(0.0, |(_, value)| value)
    }

    /// 지금 길 색.
    pub fn path_ink(&self) -> Rgba {
        self.ink.unwrap_or(path::C3.off)
    }

    /// 도로를 그리지 않는 화면에서 부른다. 옛 자리와 색이 남지 않게 한다.
    pub fn forget_road(&mut self) {
        (self.shift, self.ink) = (Shift::default(), None);
    }

    /// 화면의 크기가 바뀌었다. 옛 크기에서 잰 자리만 잊는다.
    pub fn forget_places(&mut self) {
        self.shift = Shift::default();
        self.lead.forget_place();
    }

    /// 카메라와 음영.
    pub fn draw_camera(
        &self,
        ui: &Ui<'_>,
        frame: &Frame<'_>,
        projection: &RoadProjection,
        p: &mut Painter<'_>,
    ) {
        if frame.layers.has(Layer::Camera) {
            let area = match ui.framing {
                Framing::Device => Rect::new(0.0, 0.0, ui.width(), ui.height()),
                Framing::Whole(_) | Framing::Fill => projection.content(),
            };
            road::camera::draw(ui, projection, area, frame.video.is_some(), &mut p.transformed(zoomed(ui)));
        }
        if frame.layers.has(Layer::Scrim) {
            road::scrim::draw(ui, p);
        }
    }

    /// `areas`는 도로 그림을 덜어낼 글자 자리(화면 px)다. 앞차 박스 자리를 돌려준다.
    pub fn draw(
        &mut self,
        ui: &Ui<'_>,
        frame: &Frame<'_>,
        layout: &Layout,
        projection: RoadProjection,
        areas: &[Rect],
        scene: &mut Scene,
    ) -> Option<road::lead_box::LeadPlace> {
        let now = ui.now;
        let driving = ui.drive.is_driving();
        let reach = self.reach.follow(ui.time, state::lead(now).map(|lead| lead.distance));
        let mut road_scene = RoadScene {
            road: &now.road,
            layout,
            projection,
            view: road::view(ui),
            lane_mode: driving && now.road.lane_mode,
            driving: self.driving.follow(ui, driving),
            tint: self.tint.follow(ui),
            leaving: self.leaving.follow(ui, state::is_leaving_lane(now), LEAVE_HOLD, LEAVE_FADE),
            // C4 는 좁아서 큰 카드가 뜨면 도로 위 글자가 물러난다. 경로·차선·BSD·앞차는 남는다.
            yielding: !ui.is_c3() && layout.cards.is_above,
            reach,
            surface: PathSurface::new(ui, &projection, reach),
            lead: None,
            lead_text: None,
            drift: None,
            cone: None,
            taken: Taken::default(),
        };
        road_scene.lead = self.lead.place(ui, &road_scene);
        self.shift.follow(ui.time, road_shift(ui, &road_scene));
        self.ink = Some(road_scene.path_ink(ui));

        let thin = road_layer::get(ui.device);
        let mut p = Painter::new(scene);
        if !areas.is_empty() {
            p.set_thin_areas(
                areas.iter().copied(),
                thin.mask_blur / thin.mask_scale,
                thin.mask_radius / thin.mask_scale,
            );
        }
        let mut p = p.transformed(zoomed(ui));
        p.clip(Some(road_scene.view));
        let hole = road_scene.lead.filter(|_| !areas.is_empty());
        if let Some(lead) = hole {
            p.set_hole(lead.rect(), crate::tokens::lead_box::get(ui.device).radius, thin.hole_strength);
        }
        let strength = |k: f32| if areas.is_empty() { 0.0 } else { k };
        let has = |layer| frame.layers.has(layer);
        let s = &mut road_scene;

        let mut thinned = p.thinned(strength(thin.road), hole.is_some());
        if has(Layer::RoadEdge) {
            self.edge.draw(ui, s, &mut thinned);
        }
        if has(Layer::LaneLine) {
            self.lanes.draw(ui, s, &mut thinned);
        }
        if has(Layer::Path) {
            road::path::draw(ui, s, &mut thinned);
        }
        if has(Layer::CurveWall) {
            self.curve.draw(ui, s, &mut thinned);
        }
        if has(Layer::TireTrajectory) {
            self.tires.draw(ui, s, &mut thinned);
        }
        if has(Layer::Blindspot) {
            self.blindspot.draw(ui, s, &mut p.thinned(strength(thin.blindspot), hole.is_some()));
        }
        if has(Layer::StopCone) && !s.yielding {
            road::stop_cone::draw(ui, s, &mut p);
        }
        if has(Layer::LaneMode) && ui.is_c3() && !s.yielding {
            self.guide.draw(ui, s, &mut p);
        }
        if has(Layer::CutIn) && !s.yielding {
            self.cut_in.draw(ui, s, &mut p);
        }
        if has(Layer::LeadBox) {
            self.lead.draw(ui, s, &mut p);
        }
        if !s.yielding {
            if has(Layer::PhaseLabel) {
                self.phase_label.draw(ui, s, &mut p);
            }
            reserve_hud(ui, s);
            if has(Layer::RadarTarget) {
                road::radar_target::draw(ui, s, &mut p);
            }
            if has(Layer::FollowLine) {
                self.follow.draw(ui, s, &mut p);
            }
            if has(Layer::SecondLead) {
                self.second_lead.draw(ui, s, &mut p);
            }
            if has(Layer::TireTrajectory) {
                road::tire_trajectory::draw_gauge(ui, s, &mut p);
            }
        }
        p.clip(None);
        road_scene.lead
    }
}

/// 화면 좌표의 자리를 도로 좌표로 되돌린다.
pub(crate) fn from_screen(ui: &Ui<'_>, area: Rect) -> Rect {
    let center = Point::new(ui.width() / 2.0, ui.height() / 2.0);
    Transform::around(center, 1.0 / road::zoom(ui.device)).rect(area)
}

/// 화면 글자가 이미 쓰는 자리. 도로 위 글자는 여기를 피한다.
fn reserve_hud(ui: &Ui<'_>, scene: &mut RoadScene<'_>) {
    let (view, now) = (scene.view, ui.now);
    if let Some(plot) = &scene.layout.plot {
        scene.taken.add(from_screen(ui, plot.area));
    }
    if !ui.is_c3() {
        scene.taken.add(Rect::new(0.0, 0.0, 150.0, 138.0));
        scene.taken.add(Rect::new(view.w - 84.0, 0.0, 84.0, 80.0));
        for card in &scene.layout.cards.rects {
            scene.taken.add(*card);
        }
        return;
    }
    if !scene.layout.cards.rects.is_empty() {
        scene.taken.add(Rect::new(180.0, 0.0, ui.width() - 420.0, scene.layout.cards.end));
    }
    if let Some(area) = battery::area(ui).filter(|_| scene.layout.shown.has(Layer::TirePressure)) {
        scene.taken.add(from_screen(ui, area));
    }
    if ui.is_tight() {
        let area = scene.layout.guide.as_ref().and_then(|guide| guide.turn_area(ui));
        if let Some(area) = area {
            scene.taken.add(from_screen(ui, area));
        }
        scene.taken.add(from_screen(ui, scene.layout.speed.reserved(ui)));
        return;
    }
    if now.navigation.turn.as_ref().is_some_and(|turn| turn.turn_distance > 0.0 || !turn.main_text.is_empty())
    {
        scene.taken.add(Rect::new(view.right() - 760.0, 690.0, 760.0, 360.0));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_text_follows_the_road_but_not_its_shakes() {
        let mut shift = Shift::default();
        let mut at = |time: f64, want: f32| {
            shift.follow(time, want);
            shift.last.unwrap().1
        };
        assert_eq!(at(1.0, 10.0), 10.0);
        assert_eq!(at(1.05, 13.0), 10.0);
        assert!((at(1.1, 24.0) - 11.2).abs() < 1e-4);
        assert_eq!(at(3.0, 24.0), 24.0);
    }
}
