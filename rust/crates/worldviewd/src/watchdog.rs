//! Observe only. sendcan proves command construction, not bus delivery or ECU acceptance.
use crate::fresh;
use openpilot_cereal::log_capnp::event;
use openpilot_messaging::{runtime::PubMaster, state::State};
use std::collections::VecDeque;
const MS: u64 = 1_000_000;
#[derive(Default, Clone, Copy, Debug)]
struct Request {
    addr: u32,
    bus: u8,
    mode: u8,
    stop: bool,
    raw: f32,
    value: f32,
    at: u64,
}
fn decode(addr: u32, bus: u8, x: &[u8], at: u64) -> Option<Request> {
    let bits = |n: usize, width: usize| {
        (0..width).fold(0u16, |out, i| {
            out | ((((x[(n + i) / 8] >> ((n + i) % 8)) & 1) as u16) << i)
        })
    };
    let accel = |n| (bits(n, 11) as i32 - 1023) as f32 / 100.;
    let (value, raw, mode, stop) = match (addr, x.len()) {
        (0x1a0, 32) => (accel(128), accel(140), bits(68, 3), bits(184, 2)),
        (0x421, 8) => (accel(37), accel(24), bits(13, 2), bits(15, 1)),
        _ => return None,
    };
    Some(Request {
        addr,
        bus,
        mode: mode as u8,
        stop: stop != 0,
        raw,
        value,
        at,
    })
}
#[derive(Default, Clone, Copy)]
struct Sample {
    can: Request,
    active: bool,
    lat: bool,
    pedal: bool,
    torque: bool,
    v: f32,
    a: f32,
    target: f32,
    ctrl: f32,
    cmd: f32,
    k: f32,
}
#[derive(Default)]
struct Timer(Option<u64>);
impl Timer {
    fn age(&mut self, t: u64, on: bool) -> u32 {
        if !on {
            self.0 = None;
            return 0;
        }
        (t.saturating_sub(*self.0.get_or_insert(t)) / MS).min(u32::MAX as u64) as u32
    }
}
#[derive(Default)]
pub struct Watchdog {
    request: Request,
    hyundai: Option<bool>,
    next_config_read: u64,
    last: Option<Request>,
    since: [Timer; 6],
    history: VecDeque<(u64, f32)>,
    last_seen: u64,
    published: u64,
    last_command: u64,
    mask: u32,
}
impl Watchdog {
    fn step(&mut self, s: Sample, now: u64) -> (u32, u32, f32) {
        let can = s.can;
        let at = can.at;
        if self.last.is_some_and(|p| {
            p.addr != can.addr || p.bus != can.bus || at < p.at || at - p.at > 60 * MS
        }) || now <= self.last_seen
            || now - self.last_seen > 60 * MS
        {
            self.since = Default::default();
            self.history.clear()
        }
        self.last_seen = now;
        self.last = Some(can);
        self.history.push_back((now, s.v));
        while self.history.front().is_some_and(|p| now - p.0 > 300 * MS) {
            self.history.pop_front();
        }
        let dv = self
            .history
            .front()
            .filter(|p| now - p.0 >= 150 * MS)
            .map_or(s.a, |p| (s.v - p.1) * 1e9 / (now - p.0) as f32);
        let long = s.active
            && !s.pedal
            && can.mode == 1
            && can.addr != 0
            && at <= now
            && now - at <= 60 * MS;
        let lat = s.lat && !s.torque && s.v > 3. && s.cmd.abs() * s.v * s.v >= 0.5;
        // Count only distinct command timestamps. Activation does not add a second settle delay.
        let brake = self.since[0].age(at, long && can.value <= -1.5 && s.a > -0.3 && s.v > 0.5);
        let resume = self.since[1].age(at, long && can.value >= 0.3 && s.v < 0.1) >= 1500;
        let steer = self.since[2].age(now, lat && s.k * s.cmd.signum() < 0.3 * s.cmd.abs()) >= 1000;
        let opposite =
            self.since[3].age(now, lat && s.k * s.cmd.signum() * s.v * s.v <= -0.25) >= 600;
        let extra =
            self.since[4].age(at, long && can.value >= -0.3 && s.a <= -1.5 && s.v > 0.5) >= 400;
        let suspect = self.since[5].age(now, s.v > 0.5 && (dv - s.a).abs() > 1.) >= 500;
        let flags = [
            brake >= 300,
            brake >= 400,
            resume,
            steer,
            opposite,
            extra,
            suspect,
        ];
        (
            flags
                .iter()
                .enumerate()
                .fold(0, |m, (i, f)| m | ((*f as u32) << i)),
            brake,
            dv,
        )
    }
    fn sample(&mut self, state: &State, now: u64) -> Option<Sample> {
        use event::Which::*;
        // Address 416 can mean something else on another manufacturer.
        if let Some(CarParams(Ok(cp))) = fresh(state, "carParams", now, 65000) {
            self.hyundai = Some(cp.get_brand().ok()?.to_str().ok()? == "hyundai");
        } else if self.hyundai.is_none() && now >= self.next_config_read {
            // The bus publishes only every 50 s. Read the current onroad parameter on late join.
            self.next_config_read = now + 1000 * MS;
            let bytes = openpilot_params::Params::for_runtime()
                .ok()?
                .get("CarParams")
                .ok()??;
            let msg = capnp::serialize::read_message(bytes.as_slice(), Default::default()).ok()?;
            let cp = msg
                .get_root::<openpilot_cereal::car_capnp::car_params::Reader>()
                .ok()?;
            self.hyundai = Some(cp.get_brand().ok()?.to_str().ok()? == "hyundai");
        }
        if self.hyundai != Some(true) {
            return None;
        }
        if let Some(Sendcan(Ok(frames))) = fresh(state, "sendcan", now, 60) {
            for msg in frames.iter() {
                if let Some(q) = decode(
                    msg.get_address(),
                    msg.get_src(),
                    msg.get_dat().ok()?,
                    state.topic("sendcan").ok()?.log_mono_time,
                ) {
                    self.request = q;
                }
            }
        }
        let CarState(Ok(cs)) = fresh(state, "carState", now, 60)? else {
            return None;
        };
        let CarControl(Ok(cc)) = fresh(state, "carControl", now, 60)? else {
            return None;
        };
        let act = cc.get_actuators().ok()?;
        let target =
            if let Some(LongitudinalPlan(Ok(p))) = fresh(state, "longitudinalPlan", now, 180) {
                p.get_a_target()
            } else {
                act.get_a_target()
            };
        let s = Sample {
            can: self.request,
            active: cc.get_enabled() && cc.get_long_active(),
            lat: cc.get_enabled() && cc.get_lat_active(),
            pedal: cs.get_gas_pressed() || cs.get_brake_pressed(),
            torque: cs.get_steering_pressed(),
            v: cs.get_v_ego(),
            a: cs.get_a_ego(),
            target,
            ctrl: act.get_accel(),
            cmd: act.get_curvature(),
            k: cc.get_current_curvature(),
        };
        (cs.get_can_valid()
            && [s.v, s.a, s.target, s.ctrl, s.cmd, s.k]
                .into_iter()
                .all(f32::is_finite))
        .then_some(s)
    }
    pub fn update(
        &mut self,
        state: &State,
        pubsub: &mut PubMaster,
        now: u64,
    ) -> Result<(), Box<dyn std::error::Error>> {
        if let Some(bytes) = self.record(state, now) {
            pubsub.send("worldViewCanWatchdog", &bytes)?;
        }
        Ok(())
    }
    fn record(&mut self, state: &State, now: u64) -> Option<Vec<u8>> {
        let sample = self.sample(state, now);
        let s = sample.unwrap_or_default();
        let (mask, age, dv) = if sample.is_some() {
            self.step(s, now)
        } else {
            self.since = Default::default();
            self.history.clear();
            (0, 0, 0.)
        };
        if now.saturating_sub(self.published) < 20 * MS
            && mask == self.mask
            && self.last_command == s.can.at
        {
            return None;
        }
        self.published = now;
        self.last_command = s.can.at;
        self.mask = mask;
        let mut msg = capnp::message::Builder::new_default();
        let mut root = msg.init_root::<event::Builder>();
        root.set_valid(sample.is_some());
        root.set_log_mono_time(now);
        let mut out = root.init_world_view_can_watchdog();
        out.set_long_active(s.active);
        out.set_lat_active(s.lat);
        out.set_plan_a_target(s.target);
        out.set_ctrl_accel(s.ctrl);
        out.set_a_ego(s.a);
        out.set_v_ego(s.v);
        out.set_dv_dt(dv);
        out.set_curvature(s.k);
        out.set_desired_curvature(s.cmd);
        out.set_can_addr(s.can.addr);
        out.set_can_bus(s.can.bus);
        out.set_can_time(s.can.at);
        out.set_can_mode(s.can.mode);
        out.set_stop_req(s.can.stop);
        out.set_fresh(
            sample.is_some() && s.can.addr != 0 && now.saturating_sub(s.can.at) <= 60 * MS,
        );
        out.set_can_a_req_value(s.can.value);
        out.set_can_a_req_raw(s.can.raw);
        out.set_alerts_mask(mask);
        out.set_brake_lag_ms(age);
        out.set_brake_suspect(mask & 1 != 0);
        out.set_brake_ignored(mask & 2 != 0);
        out.set_resume_ignored(mask & 4 != 0);
        out.set_steer_ignored(mask & 8 != 0);
        out.set_steer_opposite(mask & 16 != 0);
        out.set_unexpected_brake(mask & 32 != 0);
        out.set_a_ego_suspect(mask & 64 != 0);
        Some(capnp::serialize::write_message_to_words(&msg))
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn sendcan_to_cereal_with_alternating_scc_frames() {
        fn build(ns: u64, f: impl FnOnce(event::Builder)) -> Vec<u8> {
            let mut message = capnp::message::Builder::new_default();
            let mut root = message.init_root::<event::Builder>();
            root.set_valid(true);
            root.set_log_mono_time(ns);
            f(root);
            capnp::serialize::write_message_to_words(&message)
        }
        let mut state = State::new(
            &[
                "carState",
                "carControl",
                "carParams",
                "longitudinalPlan",
                "sendcan",
                "worldViewCanWatchdog",
            ],
            Default::default(),
        )
        .unwrap();
        let mut w = Watchdog::default();
        for i in 0..=41 {
            let now = (1000 + 10 * i) * MS;
            let messages = [
                build(now, |e| e.init_car_params().set_brand("hyundai")),
                build(now, |e| {
                    let mut s = e.init_car_state();
                    s.set_can_valid(true);
                    s.set_v_ego(12.);
                }),
                build(now, |e| {
                    let mut c = e.init_car_control();
                    c.set_enabled(true);
                    c.set_long_active(true);
                    c.init_actuators().set_accel(-2.);
                }),
                build(now, |e| e.init_longitudinal_plan().set_a_target(-2.1)),
                build(now, |e| {
                    let mut frames = e.init_sendcan(1);
                    let mut frame = frames.reborrow().get(0);
                    if i % 2 == 0 {
                        let mut x = [0; 32];
                        x[8] = 16;
                        x[16..20].copy_from_slice(&(823u32 | (803 << 12)).to_le_bytes());
                        frame.set_address(416);
                        frame.set_dat(&x);
                    }
                }),
            ];
            state.update(now as f64 / 1e9, &messages).unwrap();
            if let Some(msg) = w.record(&state, now) {
                state.update(now as f64 / 1e9, &[msg]).unwrap();
                let event::Which::WorldViewCanWatchdog(Ok(r)) =
                    fresh(&state, "worldViewCanWatchdog", now, 10).unwrap()
                else {
                    panic!()
                };
                assert!(r.get_fresh());
                assert_eq!(
                    (
                        r.get_can_a_req_value(),
                        r.get_can_a_req_raw(),
                        r.get_plan_a_target()
                    ),
                    (-2., -2.2, -2.1)
                );
                assert_eq!(r.get_brake_suspect(), i >= 30);
                assert_eq!(r.get_brake_ignored(), i >= 40);
            } else {
                assert_eq!(i % 2, 1)
            }
        }
    }
    fn fixture() -> Sample {
        Sample {
            v: 12.,
            active: true,
            can: Request {
                addr: 416,
                mode: 1,
                value: -2.,
                ..Default::default()
            },
            ..Default::default()
        }
    }
    #[test]
    fn decode_both() {
        let mut fd = [0; 32];
        fd[8] = 16;
        fd[23] = 1;
        fd[16..20].copy_from_slice(&(823u32 | (1123 << 12)).to_le_bytes());
        let q = decode(416, 0, &fd, 3).unwrap();
        assert_eq!((q.value, q.raw, q.mode, q.stop), (-2., 1., 1, true));
        let z = ((823u64 << 37) | (923 << 24) | (1 << 13)).to_le_bytes();
        let q = decode(1057, 0, &z, 5).unwrap();
        assert_eq!((q.value, q.raw, q.mode), (-2., -1., 1));
        assert!(decode(416, 0, &z, 0).is_none())
    }
    #[test]
    fn activation_does_not_delay() {
        for hz in [20, 50, 100] {
            let mut w = Watchdog::default();
            let mut s = fixture();
            for i in 0..=hz {
                let t = i * 1000 * MS / hz;
                s.can.at = t;
                let (m, _, _) = w.step(s, t);
                assert_eq!(m & 1 != 0, t >= 300 * MS);
                assert_eq!(m & 2 != 0, t >= 400 * MS)
            }
            s.pedal = true;
            assert_eq!(w.step(s, 1010 * MS).0 & 3, 0);
        }
    }
    #[test]
    fn stale_pedal_response_and_override_do_not_alarm() {
        for variant in 0..4 {
            let mut w = Watchdog::default();
            let mut s = fixture();
            for i in 0..100 {
                let t = i * 10 * MS;
                s.can.at = t;
                match variant {
                    0 => s.can.at = 0,
                    1 => s.a = -1.,
                    2 => s.pedal = true,
                    _ => s.can.mode = 2,
                }
                assert_eq!(w.step(s, t).0 & 3, 0)
            }
        }
    }
    #[test]
    fn other_flags() {
        for (v, value, a, flag, ms) in [
            (0., 0.3, 0., 4, 1500),
            (12., 0., -2., 32, 400),
            (12., 0., 0., 16, 600),
            (12., 0., 0., 8, 1000),
        ] {
            let mut w = Watchdog::default();
            let mut s = fixture();
            s.lat = true;
            s.cmd = 0.01;
            s.k = -0.01;
            s.v = v;
            s.a = a;
            s.can.value = value;
            for i in 0..=ms / 10 {
                let t = i * 10 * MS;
                s.can.at = t;
                assert_eq!(w.step(s, t).0 & flag != 0, i * 10 >= ms)
            }
        }
    }
}
