//! 같은 메시지가 계속 올 때 프레임마다 힙을 쓰지 않는지 센다.

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;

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
        (
            Service::ModelV2,
            encode(0, true, |e| {
                let mut m = e.init_model_v2();
                m.reborrow().init_position().set_x(&[0.0; 33][..]).unwrap();
                m.init_lane_lines(4).get(0).set_x(&[0.0; 33][..]).unwrap();
            }),
        ),
    ];
    let frame = |bench: &mut Bench| {
        for (service, bytes) in &messages {
            bench.builder.apply(*service, bytes, bench.now_ns).unwrap();
        }
        let now = bench.after(FRAME_NS);
        now.navigation.turn.is_some() && now.plot.is_some()
    };
    assert!(frame(&mut bench));
    let before = COUNT.get();
    for _ in 0..100 {
        assert!(frame(&mut bench));
    }
    assert_eq!(COUNT.get() - before, 0);
}
