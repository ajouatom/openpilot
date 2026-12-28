//! 만든 메시지로 해석부터 화면 값까지 한 번에 본다.

mod allocation;
mod blinker;
mod drive;
mod guide;
mod hostile;
mod monitor;
mod plot;
mod road;
mod shell;
mod steady;

use capnp::message::Builder;
use capnp::serialize::write_message_to_words;
use model::UiSnapshot;

use crate::car_capnp::car_state::GearShifter;
use crate::log_capnp::event;
use crate::log_capnp::live_calibration_data::Status;
use crate::log_capnp::panda_state::PandaType;
use crate::{Service, SnapshotBuilder};

const FRAME_NS: u64 = 50_000_000;
const START_NS: u64 = 1_000_000_000_000;

/// 기기 대신 메시지를 만들어 넣고 한 프레임씩 넘긴다.
struct Bench {
    builder: SnapshotBuilder,
    now_ns: u64,
}

fn encode(logged_ns: u64, valid: bool, fill: impl FnOnce(event::Builder)) -> Vec<u8> {
    let mut message = Builder::new_default();
    let mut root = message.init_root::<event::Builder>();
    root.set_log_mono_time(logged_ns);
    root.set_valid(valid);
    fill(root);
    write_message_to_words(&message)
}

impl Bench {
    fn new() -> Self {
        Self { builder: SnapshotBuilder::new(), now_ns: START_NS }
    }

    /// 시동을 켜고 주행을 시작한 뒤 필요한 것이 한 번씩 온 상태.
    fn driving() -> Self {
        let mut bench = Self::new();
        bench.start();
        bench.next();
        bench.send(Service::LiveCalibration, |e| {
            let mut m = e.init_live_calibration();
            m.set_cal_status(Status::Calibrated);
            m.set_rpy_calib(&[0.0, 0.01, 0.02][..]).unwrap();
        });
        bench.car_state(|_| {});
        bench
    }

    fn start(&mut self) {
        self.send(Service::DeviceState, |e| e.init_device_state().set_started(true));
        self.send(Service::PandaStates, |e| {
            let mut panda = e.init_panda_states(1).get(0);
            panda.set_panda_type(PandaType::Tres);
            panda.set_ignition_line(true);
        });
    }

    fn send(&mut self, service: Service, fill: impl FnOnce(event::Builder)) {
        self.send_marked(service, true, fill);
    }

    fn send_marked(&mut self, service: Service, valid: bool, fill: impl FnOnce(event::Builder)) {
        let bytes = encode(self.now_ns, valid, fill);
        self.builder.apply(service, &bytes, self.now_ns).unwrap();
    }

    fn car_state(&mut self, fill: impl FnOnce(crate::car_capnp::car_state::Builder)) {
        self.send(Service::CarState, |e| {
            let mut m = e.init_car_state();
            m.set_can_valid(true);
            m.set_v_ego(20.0);
            m.set_gear_shifter(GearShifter::Drive);
            m.set_v_cruise_cluster(80.0);
            fill(m);
        });
    }

    /// 시각을 한 프레임 넘기고 화면 값을 셈한다.
    fn next(&mut self) -> &UiSnapshot {
        self.after(FRAME_NS)
    }

    fn after(&mut self, ns: u64) -> &UiSnapshot {
        self.now_ns += ns;
        self.builder.snapshot(self.now_ns)
    }
}
