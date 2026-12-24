//! 도로 위 그림. 아래에서 위로 이 순서로만 쌓는다.
//!
//! 도로 경계 · 차선 · 경로 · 타이어 궤적 → BSD → 정지 콘 → 앞차 → 주행 상태 문구 → 레이더 → TF → 앞앞차 → 쏠림 눈금.
//! 글자끼리는 먼저 그린 쪽이 자리를 갖는다.

use scene::{Painter, Point, Rect, RoadProjection, Scene, Transform};

use super::Frame;
use crate::layout::Layout;
use crate::road::{self, PathSurface, RoadScene};
use crate::safety::blindspot::Blindspot;
use crate::state::is_full_alert;
use crate::tokens::road_layer;
use crate::{Layer, Phase, Taken, Ui};

#[derive(Default)]
pub(super) struct Parts {
    driving: Phase,
    edge: road::road_edge::RoadEdge,
    tires: road::tire_trajectory::TireTrajectory,
    blindspot: Blindspot,
    lead: road::lead_box::LeadBox,
    follow: road::follow_line::FollowLine,
    second_lead: road::second_lead::SecondLead,
}

/// 도로 좌표계는 화면보다 조금 작다. 화면 가운데를 기준으로 키워 가장자리까지 채운다.
fn zoomed(ui: &Ui<'_>) -> Transform {
    let screen = Rect::new(0.0, 0.0, ui.width(), ui.height());
    Transform::around(screen.center(), road::zoom(ui.device))
}

impl Parts {
    /// 카메라와 음영.
    pub fn draw_camera(
        &self,
        ui: &Ui<'_>,
        frame: &Frame<'_>,
        projection: &RoadProjection,
        p: &mut Painter<'_>,
    ) {
        if frame.layers.has(Layer::Camera) {
            let area = Rect::new(0.0, 0.0, ui.width(), ui.height());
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
        let mut road_scene = RoadScene {
            road: &now.road,
            layout,
            projection,
            view: road::view(ui),
            lane_mode: driving && now.road.lane_mode,
            driving: self.driving.follow(ui, driving),
            yielding: now.drive.alert.is_some() && (!ui.is_c3() || is_full_alert(now)),
            surface: PathSurface::new(ui, &projection),
            lead: None,
            lead_text: None,
            drift: None,
            cone: None,
            taken: Taken::default(),
        };
        road_scene.lead = self.lead.place(ui, &road_scene);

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
        let hole = road_scene.lead.filter(|_| !areas.is_empty() && !road_scene.yielding);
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
            road::lane_line::draw(ui, s, &mut thinned);
        }
        if has(Layer::Path) {
            road::path::draw(ui, s, &mut thinned);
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
        if has(Layer::LeadBox) {
            self.lead.draw(ui, s, &mut p);
        }
        if !s.yielding {
            if has(Layer::PhaseLabel) {
                road::phase_label::draw_on_road(ui, s, &mut p);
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

/// 화면 글자가 이미 쓰는 자리. 도로 위 글자는 여기를 피한다.
fn reserve_hud(ui: &Ui<'_>, scene: &mut RoadScene<'_>) {
    let (view, now) = (scene.view, ui.now);
    if let Some(plot) = &scene.layout.plot {
        // 그래프의 자리는 화면 좌표라 도로 좌표로 되돌린다.
        let (center, k) = (Point::new(ui.width() / 2.0, ui.height() / 2.0), road::zoom(ui.device));
        scene.taken.add(Transform::around(center, 1.0 / k).rect(plot.area));
    }
    if !ui.is_c3() {
        scene.taken.add(Rect::new(0.0, 0.0, 150.0, 138.0));
        scene.taken.add(Rect::new(view.w - 84.0, 0.0, 84.0, 80.0));
        return;
    }
    if now.drive.alert.is_some() || now.navigation.indicator.is_some() {
        scene.taken.add(Rect::new(180.0, 170.0, ui.width() - 420.0, scene.layout.top_text.end - 170.0));
    }
    if now.navigation.turn.as_ref().is_some_and(|turn| turn.turn_distance > 0.0 || !turn.main_text.is_empty())
    {
        scene.taken.add(Rect::new(view.right() - 760.0, 690.0, 760.0, 360.0));
    }
}
