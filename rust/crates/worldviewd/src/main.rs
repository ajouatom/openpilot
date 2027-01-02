//! World-View planner daemon, CAN watchdog, and direct-control plan publisher.
use openpilot_cereal::{
    custom_capnp::{
        world_view_plan::Intent,
        world_view_state::{Alignment, Flash},
    },
    log_capnp::event,
};
use openpilot_jetlink::{now_ns, worldview as wire, worldview_u1 as u1};
use openpilot_messaging::{
    runtime::{PubMaster, SubMaster},
    state::{Options, Poll},
};
use openpilot_params::Params;
use openpilot_worldviewd::{
    filter::{Filter, Plan},
    map::Index,
    map_sync,
    observe::{Observation, INPUTS},
    stabilize::{Context, Stabilizer},
    watchdog::Watchdog,
    Tokens,
};
use std::{
    collections::VecDeque,
    os::unix::net::UnixDatagram,
    path::Path,
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc,
    },
    time::Duration,
};
type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;
struct Frame {
    obs: Observation,
    ctx: Context,
    channel: usize,
}
struct Answer {
    plan: Plan,
    frame: u32,
    time: u64,
    backend: u8,
    infer: u32,
    intent: Intent,
    stop: u8,
}
#[derive(Default)]
struct Stream {
    st: Stabilizer,
    old: Option<Tokens>,
    filter: Filter,
    time: u64,
    reply: u64,
}
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct Policy {
    direct_control: bool,
    allow_no_bsd: bool,
    allow_coarse_turn: bool,
}
impl Policy {
    fn flags(self) -> u16 {
        u16::from(self.direct_control)
            | (u16::from(self.allow_no_bsd) << 1)
            | (u16::from(self.allow_coarse_turn) << 2)
    }
    fn read(params: &Params) -> Self {
        let flag = |key: &str| {
            params
                .get(key)
                .ok()
                .flatten()
                .filter(|v| !v.is_empty())
                .as_deref()
                .unwrap_or(b"0")
                == b"1"
        };
        Self {
            direct_control: flag("WorldViewDirectControl"),
            allow_no_bsd: flag("WorldViewAllowNoBsd"),
            allow_coarse_turn: flag("WorldViewAllowCoarseTurn"),
        }
    }
}

fn map_sync_enabled(params: Option<&Params>) -> bool {
    if std::env::var("WORLDVIEW_MAP_AUTO_SYNC")
        .ok()
        .is_some_and(|v| v == "1")
    {
        return true;
    }
    params.is_some_and(|p| Policy::read(p).direct_control)
}
#[derive(Default)]
struct Replay {
    // Two alternating 10 Hz histories: do not halve dwell/confirmation intervals.
    streams: [Stream; 2],
    channel: usize,
    session: u32,
    heartbeat: u64,
    queue: VecDeque<Frame>,
    last: Option<Answer>,
    last_frame: Option<u32>,
    align: u8,
    reason: &'static str,
    policy: Policy,
}
fn argmax(v: &[f32]) -> usize {
    (1..v.len()).fold(0, |j, i| if v[i] > v[j] { i } else { j })
}
impl Replay {
    fn clear(&mut self, why: &'static str) {
        self.queue.clear();
        self.last = None;
        self.streams = Default::default();
        self.reason = why
    }
    fn receive(&mut self, p: &[u8], now: u64) {
        if p.len() == 4 {
            let id = u32::from_le_bytes(p.try_into().unwrap());
            if id != self.session {
                self.clear("session");
                self.session = id
            }
            self.heartbeat = now;
            return;
        }
        if p.len() != wire::RESP {
            return;
        }
        let frame = u32::from_le_bytes(p[..4].try_into().unwrap());
        let Some(i) = self.queue.iter().position(|f| f.obs.frame == frame) else {
            return;
        };
        if !wire::response(p, frame, self.session) {
            self.reason = "invalid_response";
            self.last = None;
            return;
        }
        self.queue.drain(..i);
        let Some(f) = self.queue.pop_front() else {
            return;
        };
        self.last = None;
        if now.saturating_sub(f.obs.time) > wire::TTL || self.align != f.obs.align() {
            self.reason = "stale";
            return;
        }
        let Some(raw) = wire::decode(p, frame, self.session) else {
            self.reason = match p[16] {
                1 => "busy",
                2 => "bad_input",
                3 => "inference",
                _ => "not_ready",
            };
            return;
        };
        let s = &mut self.streams[f.channel];
        if f.obs.time.saturating_sub(s.reply) > 150_000_000 {
            s.filter = Filter::default()
        }
        s.filter.allow_no_bsd = self.policy.allow_no_bsd;
        s.reply = f.obs.time;
        let plan = s.filter.step(
            &f.obs.t,
            &f.ctx,
            &raw[..1152],
            &raw[1152..1176],
            &raw[1176..1368],
        );
        if !plan.k.is_finite()
            || !plan.a.is_finite()
            || !plan.path.as_flattened().iter().all(|v| v.is_finite())
        {
            self.reason = "nonfinite";
            return;
        }
        self.reason = if !self.policy.direct_control {
            "diagnostic_only"
        } else if self.align == 2 {
            "lost_lat_only"
        } else if plan.lat_blocked {
            "lat_blocked"
        } else if plan.blocked {
            "filtered"
        } else {
            ""
        };
        self.last = Some(Answer {
            plan,
            frame,
            time: f.obs.time,
            backend: p[22],
            infer: u32::from_le_bytes(p[18..22].try_into().unwrap()),
            intent: Intent::try_from(argmax(&raw[1368..1374]) as u16).unwrap(),
            stop: argmax(&raw[1374..]) as u8,
        });
    }
    fn activation(&self) -> (bool, bool, bool, bool, &'static str) {
        if self.session == 0 {
            return (false, false, false, true, "disconnected");
        }
        if !self.policy.direct_control {
            return (false, false, false, true, "diagnostic_only");
        }
        let Some(a) = &self.last else {
            return (false, false, false, true, self.reason);
        };
        let active_lon = true;
        let align_lat_ok = self.align == 0 || (self.align == 1 && self.policy.allow_coarse_turn);
        let active_lat = align_lat_ok && !a.plan.lat_blocked;
        let active_lc =
            active_lat && !a.plan.blocked && matches!(a.intent, Intent::LcLeft | Intent::LcRight);
        let reason = if active_lat {
            if a.plan.blocked {
                "filtered"
            } else {
                ""
            }
        } else if self.align == 2 {
            "lost_lat_only"
        } else if !align_lat_ok {
            "coarse_lat_disabled"
        } else {
            "lat_blocked"
        };
        (active_lat, active_lon, active_lc, a.plan.blocked, reason)
    }
    fn tick(
        &mut self,
        mut obs: Observation,
        socket: &UnixDatagram,
        pm: &mut PubMaster,
    ) -> Result<()> {
        let now = now_ns();
        if self.align != obs.align() {
            // Preserve stabilizer/flashing-red history across brief vision lane-line dropouts.
            self.last = None;
            self.align = obs.align();
            self.reason = "alignment";
        }
        let mut buf = [0; wire::RESP + 1];
        for _ in 0..8 {
            let Ok((n, src)) = socket.recv_from(&mut buf) else {
                break;
            };
            if src.as_pathname() == Some(Path::new(wire::PHONE)) {
                self.receive(&buf[..n], now)
            }
        }
        if self.session != 0 && now.saturating_sub(self.heartbeat) > wire::TTL {
            self.session = 0;
            self.clear("disconnected")
        }
        if self
            .last
            .as_ref()
            .is_some_and(|a| now.saturating_sub(a.time) > wire::TTL)
        {
            self.last = None;
            self.reason = "timeout"
        }
        self.queue
            .retain(|f| now.saturating_sub(f.obs.time) <= wire::TTL);
        let _ = socket.send_to(&[0], wire::PHONE);
        let mut phase = 0;
        let fresh = obs.time != 0 && self.last_frame != Some(obs.frame);
        if fresh {
            self.last_frame = Some(obs.frame);
            let idx = self.channel;
            self.channel ^= 1;
            let st = &mut self.streams[idx];
            if !(60_000_000..=140_000_000).contains(&obs.time.saturating_sub(st.time)) {
                *st = Stream::default()
            }
            st.time = obs.time;
            if let Some(prev) = &st.old {
                obs.history(prev)
            }
            st.old = Some(obs.t.clone());
            let ctx = st.st.step(&mut obs.t);
            phase = ctx.phase;
            if let Some(wvu1) = obs.pack_wvu1() {
                let count = |v: &[bool]| v.iter().filter(|x| **x).count() as u8;
                let meta = u1::TokenMeta {
                    stamp_ns: now_ns(),
                    obs_time_ns: obs.time,
                    frame_id: obs.frame,
                    align: obs.align(),
                    flash_phase: phase as u8,
                    n_lanes: count(&obs.t.mask[..96]),
                    n_agents: count(&obs.t.mask[96..128]),
                    n_elements: count(&obs.t.mask[128..144]),
                    channel: idx as u8,
                    map_hash: obs.hash,
                    link_row: obs.row.unwrap_or(-1),
                };
                let extra = openpilot_worldviewd::encode_filter_state(&obs.t, &ctx);
                let _ =
                    u1::write_token_snapshot(Path::new(u1::SHM_TOKENS_PATH), &meta, &wvu1, &extra);
            }
            if self.session != 0 {
                match obs.pack_with_flags(self.session, now_ns(), self.policy.flags()) {
                    Some(p) if socket.send_to(&p, wire::PHONE).is_ok() => {
                        self.queue.push_back(Frame {
                            obs: Observation {
                                t: obs.t.clone(),
                                ..obs
                            },
                            ctx,
                            channel: idx,
                        })
                    }
                    _ => self.clear("invalid_input_or_ipc"),
                }
            }
        } else if obs.time == 0 {
            self.clear("no_observation")
        }
        let unified = if self.session == 0 {
            u1::read_plan_report(Path::new(u1::SHM_PLAN_PATH), now, u1::SHM_TTL_NS)
        } else {
            None
        };
        let mut message = capnp::message::Builder::new_default();
        let mut root = message.init_root::<event::Builder>();
        root.set_log_mono_time(now);
        root.set_valid(true);
        let mut state = root.init_world_view_state();
        state.set_frame_id(obs.frame);
        state.set_session(self.session);
        state.set_connected(self.session != 0 || unified.is_some());
        state.set_negotiated(self.session != 0 || unified.is_some());
        state.set_map_hash(obs.hash);
        state.set_link_row(obs.row.unwrap_or(-1));
        state.set_align_state(match self.align {
            0 => Alignment::Locked,
            1 => Alignment::Coarse,
            _ => Alignment::Lost,
        });
        state.set_lat_std_cm(200);
        state.set_lon_std_cm(1000);
        state.set_flash_state(Flash::try_from(phase as u16).unwrap_or(Flash::Idle));
        let count = |v: &[bool]| v.iter().filter(|x| **x).count() as u8;
        state.set_n_lanes(count(&obs.t.mask[..96]));
        state.set_n_agents(count(&obs.t.mask[96..128]));
        state.set_n_elements(count(&obs.t.mask[128..144]));
        if let Some(rep) = &unified {
            state.set_active_mode(if rep.direct_control { 5 } else { 1 });
            state.set_reject_reason(&rep.reject_reason);
        } else {
            let (_, _, _, _, reject_reason) = self.activation();
            state.set_active_mode(if self.policy.direct_control { 4 } else { 1 });
            state.set_reject_reason(reject_reason);
        }
        pm.send(
            "worldViewState",
            &capnp::serialize::write_message_to_words(&message),
        )?;
        let mut message = capnp::message::Builder::new_default();
        let mut root = message.init_root::<event::Builder>();
        root.set_log_mono_time(now);
        if let Some(rep) = &unified {
            root.set_valid(rep.valid);
            let mut plan = root.init_world_view_plan();
            plan.set_valid(rep.valid);
            plan.set_active_lat(rep.active_lat);
            plan.set_active_lon(rep.active_lon);
            plan.set_active_lane_change(rep.active_lane_change);
            plan.set_safety_blocked(rep.safety_blocked);
            plan.set_reject_reason(&rep.reject_reason);
            plan.set_frame_id(rep.frame_id);
            plan.set_capture_ns(rep.capture_ns);
            plan.set_infer_us(rep.infer_us);
            plan.set_backend_code(rep.backend_code);
            plan.set_best_mode(rep.best_mode);
            plan.set_intent(Intent::try_from(u16::from(rep.intent)).unwrap_or(Intent::Keep));
            plan.set_stop_reason(rep.stop_reason);
            plan.set_desired_accel(rep.desired_accel);
            plan.set_desired_curvature(rep.desired_curvature);
            plan.reborrow().init_traj_x(16);
            plan.reborrow().init_traj_y(16);
            plan.reborrow().init_traj_v(16);
            for (i, p) in rep.traj.iter().enumerate() {
                plan.reborrow().get_traj_x()?.set(i as u32, p[0]);
                plan.reborrow().get_traj_y()?.set(i as u32, p[1]);
                plan.reborrow().get_traj_v()?.set(i as u32, p[2]);
            }
        } else {
            let (active_lat, active_lon, active_lc, safety_blocked, reject_reason) =
                self.activation();
            root.set_valid(self.last.is_some());
            let mut plan = root.init_world_view_plan();
            plan.set_valid(active_lat || active_lon);
            plan.set_active_lat(active_lat);
            plan.set_active_lon(active_lon);
            plan.set_active_lane_change(active_lc);
            plan.set_safety_blocked(safety_blocked);
            plan.set_reject_reason(reject_reason);
            if let Some(a) = &self.last {
                plan.set_frame_id(a.frame);
                plan.set_capture_ns(a.time);
                plan.set_infer_us(a.infer);
                plan.set_backend_code(a.backend);
                plan.set_best_mode(a.plan.pick as u8);
                plan.set_intent(a.intent);
                plan.set_stop_reason(a.stop);
                plan.set_desired_accel(a.plan.a);
                plan.set_desired_curvature(a.plan.k);
                plan.reborrow().init_traj_x(16);
                plan.reborrow().init_traj_y(16);
                plan.reborrow().init_traj_v(16);
                for (i, p) in a.plan.path.iter().enumerate() {
                    plan.reborrow().get_traj_x()?.set(i as u32, p[0]);
                    plan.reborrow().get_traj_y()?.set(i as u32, p[1]);
                    plan.reborrow().get_traj_v()?.set(i as u32, p[2]);
                }
            }
        }
        pm.send(
            "worldViewPlan",
            &capnp::serialize::write_message_to_words(&message),
        )?;
        Ok(())
    }
}
const MONITOR_INPUTS: &[&str] = &[
    "sendcan",
    "carControl",
    "carState",
    "longitudinalPlan",
    "carParams",
];

fn monitor_options() -> Options {
    Options {
        poll: Poll::One("sendcan".into()),
        ..Default::default()
    }
}

fn observer_options() -> Options {
    Options {
        poll: Poll::One("modelV2".into()),
        ..Default::default()
    }
}

fn monitor(stop: &AtomicBool) -> Result<()> {
    let mut sub = SubMaster::for_runtime(MONITOR_INPUTS, monitor_options())?;
    let mut pm = PubMaster::for_runtime(&["worldViewCanWatchdog"])?;
    let mut w = Watchdog::default();
    while !stop.load(Ordering::Relaxed) {
        sub.update(Duration::from_millis(20))?;
        w.update(&sub.state, &mut pm, now_ns())?
    }
    Ok(())
}
fn observer(stop: &AtomicBool) -> Result<()> {
    let map_cfg = map_sync::Config::from_env();
    let base_dir = map_cfg.base_dir();
    let ext_dir = map_cfg.ext_dir();
    let mut index = Index::open(&base_dir, &ext_dir);
    let map_ready = Arc::new(AtomicBool::new(false));
    let sync_stop = Arc::new(AtomicBool::new(false));
    let sync_thread = if index.is_none() {
        let stop_flag = sync_stop.clone();
        let ready_flag = map_ready.clone();
        Some(std::thread::spawn(move || {
            let sync_params = Params::for_runtime().ok();
            map_sync::sync_loop_when(&stop_flag, Some(ready_flag), move || {
                map_sync_enabled(sync_params.as_ref())
            });
        }))
    } else {
        None
    };
    let socket = wire::bind(wire::DAEMON)?;
    let mut sub = SubMaster::for_runtime(INPUTS, observer_options())?;
    let mut pm = PubMaster::for_runtime(&["worldViewState", "worldViewPlan"])?;
    let params = Params::for_runtime().ok();
    let mut replay = Replay::default();
    if let Some(p) = &params {
        replay.policy = Policy::read(p);
    }
    let mut ticks = 0u64;
    let result = (|| -> Result<()> {
        while !stop.load(Ordering::Relaxed) {
            sub.update(Duration::from_millis(55))?;
            if ticks.is_multiple_of(20) {
                if let Some(p) = &params {
                    replay.policy = Policy::read(p);
                }
                if index.is_none() && map_ready.load(Ordering::Acquire) {
                    index = Index::open(&base_dir, &ext_dir);
                }
            }
            ticks = ticks.wrapping_add(1);
            let obs = Observation::read(&sub.state, now_ns(), index.as_ref()).unwrap_or_default();
            replay.tick(obs, &socket, &mut pm)?;
        }
        Ok(())
    })();
    sync_stop.store(true, Ordering::Relaxed);
    if let Some(handle) = sync_thread {
        let _ = handle.join();
    }
    result
}
fn main() -> Result<()> {
    let stop = Arc::new(AtomicBool::new(false));
    for signal in [signal_hook::consts::SIGINT, signal_hook::consts::SIGTERM] {
        signal_hook::flag::register(signal, stop.clone())?;
    }
    if std::env::args().any(|a| a == "--sync-map") {
        let sync_params = Params::for_runtime().ok();
        map_sync::sync_loop_when(&stop, None, move || map_sync_enabled(sync_params.as_ref()));
        return Ok(());
    }
    let quit = stop.clone();
    let thread = std::thread::spawn(move || {
        while !quit.load(Ordering::Relaxed) {
            if let Err(e) = observer(&quit) {
                eprintln!("worldview observer: {e}");
                std::thread::sleep(Duration::from_secs(1))
            }
        }
    });
    let result = monitor(&stop);
    stop.store(true, Ordering::Relaxed);
    let _ = thread.join();
    result
}

#[cfg(test)]
mod tests {
    use super::*;
    fn queued() -> Replay {
        let mut obs = Observation {
            frame: 7,
            time: 200,
            ..Default::default()
        };
        obs.t.mask[0] = true;
        let ctx = Stabilizer::default().step(&mut obs.t);
        Replay {
            session: 77,
            align: 1,
            queue: VecDeque::from([Frame {
                obs,
                ctx,
                channel: 0,
            }]),
            ..Default::default()
        }
    }
    fn response() -> Vec<u8> {
        let mut p = vec![0; wire::RESP];
        p[..4].copy_from_slice(&7u32.to_le_bytes());
        p[4..8].copy_from_slice(&77u32.to_le_bytes());
        p[8..16].copy_from_slice(&wire::MODEL.to_le_bytes());
        p[2327 + 2..2327 + 4].copy_from_slice(&0x3c00u16.to_le_bytes());
        p[2759 + 6..2759 + 8].copy_from_slice(&0x3c00u16.to_le_bytes());
        p[2771 + 4..2771 + 6].copy_from_slice(&0x3c00u16.to_le_bytes());
        let crc = crc32fast::hash(&p[..2783]);
        p[2783..].copy_from_slice(&crc.to_le_bytes());
        p
    }
    #[test]
    fn output_order() {
        let mut r = queued();
        r.receive(&response(), 300);
        let a = r.last.unwrap();
        assert_eq!(a.plan.pick, 1);
        assert_eq!(a.intent, Intent::TurnLeft);
        assert_eq!(a.stop, 2);
    }
    #[test]
    fn stale_session_and_alignment() {
        let p = response();
        let mut r = queued();
        r.receive(&p, 201 + wire::TTL);
        assert!(r.last.is_none());
        let mut r = queued();
        r.align = 2;
        r.receive(&p, 300);
        assert!(r.last.is_none());
        let mut r = queued();
        r.receive(&123u32.to_le_bytes(), 250);
        r.receive(&p, 300);
        assert!(r.last.is_none() && r.queue.is_empty());
    }
    #[test]
    fn direct_control_activation_gates_and_policy_flags() {
        let mut r = queued();
        r.receive(&response(), 300);
        // Default policy is opt-in (all flags off -> diagnostic_only).
        assert_eq!(r.policy.flags(), 0b000);
        assert_eq!(
            r.activation(),
            (false, false, false, true, "diagnostic_only")
        );

        // Opt-in direct_control=true, COARSE + allow_coarse_turn=true => lat+lon active.
        r.policy = Policy {
            direct_control: true,
            allow_no_bsd: true,
            allow_coarse_turn: true,
        };
        assert_eq!(r.policy.flags(), 0b111);
        let (lat, lon, lc, _, _) = r.activation();
        assert!(lat && lon && !lc);

        // LcLeft intent when unblocked activates lane change.
        if let Some(a) = &mut r.last {
            a.intent = Intent::LcLeft;
            a.plan.blocked = false;
            a.plan.lat_blocked = false;
        }
        assert_eq!(r.activation(), (true, true, true, false, ""));

        // LOST alignment keeps longitudinal active while disabling lateral & lane change.
        r.align = 2;
        assert_eq!(r.activation(), (false, true, false, false, "lost_lat_only"));

        // COARSE with allow_coarse_turn=false disables lateral, keeps longitudinal.
        r.align = 1;
        r.policy.allow_coarse_turn = false;
        assert_eq!(
            r.activation(),
            (false, true, false, false, "coarse_lat_disabled")
        );

        // direct_control=false disables all actuation cleanly.
        r.policy.direct_control = false;
        assert_eq!(
            r.activation(),
            (false, false, false, true, "diagnostic_only")
        );
    }

    #[test]
    fn submaster_configs_are_accepted() {
        let monitor_state =
            openpilot_messaging::state::State::new(MONITOR_INPUTS, monitor_options())
                .expect("monitor SubMaster config must be valid");
        assert!(monitor_state.update_frequency > 0.0);
        let observer_state = openpilot_messaging::state::State::new(INPUTS, observer_options())
            .expect("observer SubMaster config must be valid");
        assert!(observer_state.update_frequency > 0.0);
    }
}
