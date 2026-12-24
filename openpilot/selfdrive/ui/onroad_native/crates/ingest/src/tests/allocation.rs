//! 같은 메시지가 계속 올 때 프레임마다 힙을 쓰지 않는지 센다.

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;

use super::steady::{Scene, fill_model};
use super::{Bench, FRAME_NS, encode};
use crate::Service;

struct Counting;

thread_local! {
    static COUNT: Cell<u64> = const { Cell::new(0) };
}

// SAFETY: 세기만 하고 할당은 모두 시스템에 그대로 넘긴다.
unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        COUNT.set(COUNT.get() + 1);
        // SAFETY: 부른 쪽이 지킨 조건을 그대로 넘긴다.
        unsafe { System.alloc(layout) }
    }

    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        // SAFETY: `alloc`이 시스템에서 받은 자리다.
        unsafe { System.dealloc(ptr, layout) }
    }
}

#[global_allocator]
static ALLOCATOR: Counting = Counting;

#[test]
fn steady_frames_do_not_allocate() {
    let mut bench = Bench::driving();
    bench.builder.inputs_mut().files.settings.show_plot_mode = 3;
    let messages = [
        (
            Service::CarrotMan,
            encode(0, true, |e| {
                let mut m = e.init_carrot_man();
                m.set_x_turn_info(1);
                m.set_sz_pos_road_name("시험로");
                m.set_desired_speed(40);
                m.set_desired_source("cam");
                m.set_vehicle_navi_junction_type(1);
                m.set_vehicle_navi_junction_distance(120);
            }),
        ),
        (
            Service::SelfdriveState,
            encode(0, true, |e| {
                let mut m = e.init_selfdrive_state();
                m.set_alert_size(crate::log_capnp::selfdrive_state::AlertSize::Small);
                m.set_alert_text1("시험 경고");
            }),
        ),
    ];
    // 장면이 이어져야 앞의 선과 섞고, 앞차는 사라졌다 나타나야 이어 두는 길까지 지난다.
    let scenes: Vec<_> = (0..101)
        .map(|i| {
            let seen_ns = bench.now_ns + i * FRAME_NS;
            let scene = Scene { turning: 0.05, soon: Some([30.0, -2.0]), ..Scene::default() };
            [
                (Service::ModelV2, encode(0, true, |e| fill_model(e.init_model_v2(), seen_ns, &scene))),
                (
                    Service::LivePose,
                    encode(0, true, |e| {
                        let mut m = e.init_live_pose();
                        m.set_timestamp(seen_ns);
                        m.init_angular_velocity_device().set_y(0.01);
                    }),
                ),
                (
                    Service::RadarState,
                    encode(0, true, |e| {
                        let mut lead = e.init_radar_state().init_lead_one();
                        lead.set_status(i % 4 == 0);
                        lead.set_d_rel(40.0);
                        lead.set_radar(true);
                        lead.set_radar_track_id(0);
                    }),
                ),
            ]
        })
        .collect();
    let frame = |bench: &mut Bench, i: usize| {
        for (service, bytes) in messages.iter().chain(&scenes[i]) {
            bench.builder.apply(*service, bytes, bench.now_ns).unwrap();
        }
        let now = bench.after(FRAME_NS);
        let road = !now.road.path.is_empty() && !now.road.curve.lateral.is_empty() && now.road.lead.is_some();
        road && now.navigation.turn.is_some() && now.plot.is_some()
    };
    assert!(frame(&mut bench, 0));
    let before = COUNT.get();
    for i in 1..=100 {
        assert!(frame(&mut bench, i));
    }
    assert_eq!(COUNT.get() - before, 0);
}
