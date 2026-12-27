//! 도로 위 떨림을 줄이고 앞길을 읽는 일을 메시지부터 화면 값까지 본다. 셈 하나하나는 `derive/steady`에서 본다.

use model::{CutIn, Lead, LeadSource};

use super::Bench;
use crate::Service;
use crate::log_capnp::{LaneChangeState, model_data_v2};

/// 72 km/h 로 달리며 모델이 본 장면. 한 프레임에 1 m 나아간다.
pub(super) struct Scene {
    /// 길과 차선의 오른쪽 자리(m)
    pub path_y: f32,
    pub lane_y: f32,
    /// 오른쪽으로 도는 빠르기(rad/s)
    pub turning: f32,
    /// 카메라가 본 지금의 앞차와 2초 뒤의 앞차. 앞으로, 오른쪽으로(m)
    pub now: Option<[f32; 2]>,
    pub soon: Option<[f32; 2]>,
    /// 당근이 차선을 옮기는 중
    pub moving: bool,
}

impl Default for Scene {
    fn default() -> Self {
        Self { path_y: 0.0, lane_y: 1.8, turning: 0.0, now: None, soon: None, moving: false }
    }
}

pub(super) fn fill_model(mut m: model_data_v2::Builder, seen_ns: u64, scene: &Scene) {
    let x: [f32; 33] = core::array::from_fn(|i| i as f32 * 2.5);
    let seconds: [f32; 33] = core::array::from_fn(|i| i as f32 * 0.2);
    let mut path = m.reborrow().init_position();
    path.set_t(&seconds[..]).unwrap();
    path.set_x(&x[..]).unwrap();
    path.set_y(&[scene.path_y; 33][..]).unwrap();
    path.set_z(&[1.2; 33][..]).unwrap();
    let mut lanes = m.reborrow().init_lane_lines(4);
    for i in 0..4 {
        let mut lane = lanes.reborrow().get(i);
        lane.set_x(&x[..]).unwrap();
        lane.set_y(&[scene.lane_y; 33][..]).unwrap();
        lane.set_z(&[1.2; 33][..]).unwrap();
    }
    m.set_lane_line_probs(&[0.9; 4][..]).unwrap();
    let mut leads = m.reborrow().init_leads_v3(2);
    for (i, car) in [scene.now, scene.soon].into_iter().enumerate() {
        let mut lead = leads.reborrow().get(i as u32);
        let [ahead, right] = car.unwrap_or_default();
        lead.set_prob(if car.is_some() { 0.9 } else { 0.1 });
        lead.set_x(&[ahead][..]).unwrap();
        lead.set_y(&[right][..]).unwrap();
        lead.set_x_std(&[2.0][..]).unwrap();
    }
    m.set_timestamp_eof(seen_ns);
    if scene.moving {
        m.reborrow().init_meta().set_lane_change_state(LaneChangeState::LaneChangeStarting);
    }
    let mut speed = m.reborrow().init_velocity();
    speed.set_x(&[20.0; 33][..]).unwrap();
    speed.set_y(&[0.0; 33][..]).unwrap();
    speed.set_z(&[0.0; 33][..]).unwrap();
    let mut turning = m.init_orientation_rate();
    turning.set_x(&[0.0; 33][..]).unwrap();
    turning.set_y(&[0.0; 33][..]).unwrap();
    turning.set_z(&[scene.turning; 33][..]).unwrap();
}

fn see(bench: &mut Bench, scene: &Scene) {
    let seen_ns = bench.now_ns;
    bench.send(Service::ModelV2, |e| fill_model(e.init_model_v2(), seen_ns, scene));
}

/// 레이더가 잰 거리, 왼쪽 자리, 트랙 번호. 없으면 앞차가 없다는 소식이다.
fn radar(bench: &mut Bench, lead: Option<(f32, f32, i32)>) {
    bench.send(Service::RadarState, |e| {
        let mut m = e.init_radar_state().init_lead_one();
        if let Some((distance, left, id)) = lead {
            m.set_status(true);
            m.set_d_rel(distance);
            m.set_y_rel(left);
            m.set_v_rel(-2.0);
            m.set_radar(true);
            m.set_radar_track_id(id);
        }
    });
}

#[test]
fn lines_shake_less_and_start_over_after_a_gap() {
    let mut bench = Bench::driving();
    let mut lane = |lane_y: f32, frames: u64| {
        see(&mut bench, &Scene { lane_y, ..Scene::default() });
        let road = &bench.after(frames * super::FRAME_NS).road;
        assert_eq!((road.lane_show, road.lanes[1].len()), ([1.0; 4], 33));
        // 왼쪽 차선이라 칠한 선의 가운데로 9 cm 옮겨 온다.
        road.lanes[1][4].y + 0.09
    };
    let same = |a: f32, b: f32| (a - b).abs() < 1e-4;
    assert!(same(lane(1.8, 1), 1.8));
    for i in 0..20 {
        let shake = if i % 2 == 0 { 0.05 } else { -0.05 };
        assert!((lane(1.8 + shake, 1) - 1.8).abs() < 0.02, "{i}");
    }
    lane(1.8, 10);
    assert!(same(lane(1.9, 1), 1.9), "끊긴 뒤에는 앞의 선과 섞지 않는다");
}

#[test]
fn a_lost_lead_is_held_for_a_moment() {
    let mut bench = Bench::driving();
    let mut lead = |found: Option<(f32, f32, i32)>| -> Option<Lead> {
        see(&mut bench, &Scene::default());
        radar(&mut bench, found);
        bench.next().road.lead
    };
    lead(None);
    let found = lead(Some((30.0, 0.5, 7))).unwrap();
    assert_eq!((found.distance, found.lateral, found.source), (30.0, 0.5, LeadSource::Track));
    for i in 1..8 {
        let held = lead(None).unwrap();
        assert!((held.distance - (30.0 - 0.1 * i as f32)).abs() < 0.001 && held.lateral == 0.5, "{i}");
    }
    lead(None);
    assert_eq!(lead(None), None);
    assert_eq!(lead(Some((25.0, 0.5, 7))).unwrap().distance, 25.0, "새로 잡히면 바로 보인다");
}

#[test]
fn a_radar_without_a_side_borrows_the_camera() {
    let mut bench = Bench::driving();
    let mut lateral = |now: Option<[f32; 2]>| {
        see(&mut bench, &Scene { path_y: 1.0, now, ..Scene::default() });
        radar(&mut bench, Some((30.0, 0.0, 0)));
        let lead = bench.next().road.lead.unwrap();
        assert_eq!(lead.source, LeadSource::Scc);
        lead.lateral
    };
    assert_eq!(lateral(None), -1.0, "카메라가 못 봤으면 길 위에 있다");
    for _ in 0..40 {
        lateral(Some([31.5, 2.0]));
    }
    assert!((lateral(Some([31.5, 2.0])) + 2.0).abs() < 0.01);
    assert!((lateral(Some([60.0, -1.0])) + 2.0).abs() < 0.01, "거리가 다르면 다른 차다");
}

#[test]
fn a_right_bend_is_positive() {
    let mut bench = Bench::driving();
    let mut curve = |turning: f32| {
        see(&mut bench, &Scene { turning, ..Scene::default() });
        bench.next().road.curve.clone()
    };
    let first = curve(0.1);
    assert_eq!((first.travelled, first.lateral.len()), (0.0, 80));
    assert!((first.lateral[40] - 2.0).abs() < 0.001);
    let second = curve(0.1);
    assert!((second.travelled - 1.0).abs() < 0.001);
    assert!(curve(f32::NAN).lateral.is_empty(), "움직임을 모르면 처음부터 다시 본다");
    assert!((curve(-0.1).lateral[40] + 2.0).abs() < 0.001);

    // 깔린 장면이 모델보다 앞서면 그만큼 더 달린 것이다.
    let now_ns = bench.now_ns;
    bench.builder.inputs_mut().shown_ns = Some(now_ns);
    assert!((bench.next().road.curve.travelled - 1.0).abs() < 0.001);
}

#[test]
fn a_merging_car_is_announced() {
    let mut bench = Bench::driving();
    let mut merge = |lead: Option<f32>, soon: Option<[f32; 2]>| -> Option<CutIn> {
        let now = lead.map(|distance| [distance, 0.0]);
        see(&mut bench, &Scene { now, soon, ..Scene::default() });
        radar(&mut bench, lead.map(|distance| (distance, 0.5, 7)));
        bench.next().road.cut_in
    };
    let left = Some([31.52, -2.0]);
    assert_eq!((merge(None, left), merge(None, left)), (None, None));
    let shown = merge(None, left).unwrap();
    assert!(!shown.from_right && (shown.distance - 30.0).abs() < 0.001);
    assert!((0..5).all(|_| merge(None, None).is_some()));
    assert_eq!(merge(None, None), None);
    // 멀리 있는 차, 내 길 한가운데의 차, 이미 앞에 있는 차
    for (lead, soon) in [(None, [60.0, 2.0]), (None, [30.0, 0.2]), (Some(32.0), [31.5, 2.0])] {
        assert!((0..5).all(|_| merge(lead, Some(soon)).is_none()), "{soon:?}");
    }
    let right = Some([20.0, 2.0]);
    assert!((0..5).any(|_| merge(Some(32.0), right).is_some_and(|car| car.from_right)), "앞차보다 가깝다");
}

/// 내가 들어갈 차로의 차가 곧 앞차가 되는 것은 끼어들기가 아니다.
#[test]
fn my_own_lane_change_is_not_a_cut_in() {
    let seen = |left: bool, right: bool, moving: bool| {
        let mut bench = Bench::driving();
        bench.car_state(|mut m| {
            m.set_v_ego(20.0);
            m.set_left_blinker(left);
            m.set_right_blinker(right);
        });
        let scene = Scene { soon: Some([31.5, -2.0]), moving, ..Scene::default() };
        (0..5).any(|_| {
            see(&mut bench, &scene);
            radar(&mut bench, None);
            bench.next().road.cut_in.is_some()
        })
    };
    assert!(seen(false, false, false));
    assert!(!seen(true, false, false), "들어가려는 쪽");
    assert!(seen(false, true, false), "반대쪽은 알린다");
    assert!(seen(true, true, false), "비상등");
    assert!(!seen(false, false, true), "옮기는 중");
}
