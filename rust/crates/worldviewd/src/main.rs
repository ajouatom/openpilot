//! Diagnostic worldview observer. Publishers deliberately exclude actuator/plan owners.
use openpilot_cereal::{
    custom_capnp::{
        world_view_plan::Intent,
        world_view_state::{Alignment, Flash},
    },
    log_capnp::event,
};
use openpilot_jetlink::{now_ns, worldview as wire};
use openpilot_messaging::{
    runtime::{PubMaster, SubMaster},
    state::{Options, Poll},
};
use openpilot_worldviewd::{
    filter::{Filter, Plan},
    map::Index,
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
        self.reason = if self.align == 2 {
            "lost"
        } else if plan.blocked {
            "filtered"
        } else {
            "diagnostic_only"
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
    fn tick(
        &mut self,
        mut obs: Observation,
        socket: &UnixDatagram,
        pm: &mut PubMaster,
    ) -> Result<()> {
        let now = now_ns();
        if self.align != obs.align() {
            self.clear("alignment");
            self.align = obs.align()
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
            if self.session != 0 {
                match obs.pack(self.session, now_ns()) {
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
        let mut message = capnp::message::Builder::new_default();
        let mut root = message.init_root::<event::Builder>();
        root.set_log_mono_time(now);
        root.set_valid(true);
        let mut state = root.init_world_view_state();
        state.set_frame_id(obs.frame);
        state.set_session(self.session);
        state.set_connected(self.session != 0);
        state.set_negotiated(self.session != 0);
        state.set_map_hash(obs.hash);
        state.set_link_row(obs.row.unwrap_or(-1));
        state.set_align_state(if self.align == 1 {
            Alignment::Coarse
        } else {
            Alignment::Lost
        });
        state.set_lat_std_cm(200);
        state.set_lon_std_cm(1000);
        state.set_flash_state(Flash::try_from(phase as u16).unwrap_or(Flash::Idle));
        let count = |v: &[bool]| v.iter().filter(|x| **x).count() as u8;
        state.set_n_lanes(count(&obs.t.mask[..96]));
        state.set_n_agents(count(&obs.t.mask[96..128]));
        state.set_n_elements(count(&obs.t.mask[128..144]));
        state.set_active_mode(1);
        state.set_reject_reason(if self.session == 0 {
            "disconnected"
        } else {
            self.reason
        });
        pm.send(
            "worldViewState",
            &capnp::serialize::write_message_to_words(&message),
        )?;
        let mut message = capnp::message::Builder::new_default();
        let mut root = message.init_root::<event::Builder>();
        root.set_log_mono_time(now);
        root.set_valid(self.last.is_some());
        let mut plan = root.init_world_view_plan();
        // No control authorization. The event-level validity describes telemetry only.
        plan.set_valid(false);
        plan.set_safety_blocked(true);
        plan.set_reject_reason(if self.session == 0 {
            "disconnected"
        } else {
            self.reason
        });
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
        pm.send(
            "worldViewPlan",
            &capnp::serialize::write_message_to_words(&message),
        )?;
        Ok(())
    }
}
fn monitor(stop: &AtomicBool) -> Result<()> {
    let mut sub = SubMaster::for_runtime(
        &[
            "sendcan",
            "carControl",
            "carState",
            "longitudinalPlan",
            "carParams",
        ],
        Options {
            poll: Poll::One("sendcan".into()),
            frequency: Some(100.),
            ..Default::default()
        },
    )?;
    let mut pm = PubMaster::for_runtime(&["worldViewCanWatchdog"])?;
    let mut w = Watchdog::default();
    while !stop.load(Ordering::Relaxed) {
        sub.update(Duration::from_millis(20))?;
        w.update(&sub.state, &mut pm, now_ns())?
    }
    Ok(())
}
fn observer(stop: &AtomicBool) -> Result<()> {
    let index = Index::open(
        Path::new("/data/media/0/wv_map_kr"),
        Path::new("/data/media/0/wv_map_kr_v2"),
    );
    let socket = wire::bind(wire::DAEMON)?;
    let mut sub = SubMaster::for_runtime(
        INPUTS,
        Options {
            poll: Poll::One("modelV2".into()),
            frequency: Some(20.),
            ..Default::default()
        },
    )?;
    let mut pm = PubMaster::for_runtime(&["worldViewState", "worldViewPlan"])?;
    let mut replay = Replay::default();
    while !stop.load(Ordering::Relaxed) {
        sub.update(Duration::from_millis(55))?;
        let obs = Observation::read(&sub.state, now_ns(), index.as_ref()).unwrap_or_default();
        replay.tick(obs, &socket, &mut pm)?;
    }
    Ok(())
}
fn main() -> Result<()> {
    let stop = Arc::new(AtomicBool::new(false));
    for signal in [signal_hook::consts::SIGINT, signal_hook::consts::SIGTERM] {
        signal_hook::flag::register(signal, stop.clone())?;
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
}
