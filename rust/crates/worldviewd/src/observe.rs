use crate::{map::Index, *};
use openpilot_cereal::log_capnp::event::Which::*;
use openpilot_jetlink::worldview as wire;
use openpilot_messaging::state::State;
use openpilot_parallax::math::to_half;
pub const INPUTS: &[&str] = &[
    "carState",
    "carControl",
    "carParams",
    "longitudinalPlan",
    "radarState",
    "liveTracks",
    "modelV2",
    "gpsLocationExternal",
    "gpsLocation",
    "carrotNavi",
    "nooInput",
    "nooAux",
    "navInstructionCarrot",
];
#[derive(Default)]
pub struct Observation {
    pub t: Tokens,
    pub frame: u32,
    pub time: u64,
    pub row: Option<i32>,
    pub hash: u64,
}
impl Observation {
    pub fn align(&self) -> u8 {
        if self.t.mask[0] || self.row.is_some() {
            1
        } else {
            2
        }
    }
    fn agent(&mut self, x: f32, y: f32, v: f32, vy: f32, radar: bool, p: f32) {
        if ![x, y, v, vy, p].into_iter().all(f32::is_finite)
            || x < -15.
            || x > 150.
            || y.abs() > 40.
            || p < 0.5
        {
            return;
        }
        let Some(i) = self.t.mask[96..128].iter().position(|k| !*k) else {
            return;
        };
        if self.t.agent[..i]
            .iter()
            .any(|a| (a[0] - x).hypot(a[1] - y) < 1.5)
        {
            return;
        }
        let a = &mut self.t.agent[i];
        a[..8].copy_from_slice(&[x, y, if v < -1. { -1. } else { 1. }, 0., v, vy, 4.6, 1.9]);
        a[40] = 1.;
        a[44] = p;
        a[45] = if radar { 0.7 } else { 2. };
        a[46] = 1.;
        a[47] = b(radar);
        a[49] = b(v.abs() < 0.5);
        a[51] = b(x > 60.);
        self.t.mask[96 + i] = true;
    }
    pub fn read(state: &State, now: u64, map: Option<&Index>) -> Option<Self> {
        let CarState(Ok(cs)) = fresh(state, "carState", now, 100)? else {
            return None;
        };
        let ModelV2(Ok(model)) = fresh(state, "modelV2", now, 125)? else {
            return None;
        };
        let v = cs.get_v_ego();
        if !cs.get_can_valid() || !v.is_finite() || v < -0.5 {
            return None;
        }
        let v = v.max(0.);
        let mut obs = Self {
            frame: model.get_frame_id(),
            time: state.topic("modelV2").ok()?.log_mono_time,
            hash: map.map_or(0, |m| m.hash),
            ..Default::default()
        };
        let z = &mut obs.t.ego;
        z[0] = v;
        z[1] = cs.get_a_ego();
        z[4] = b(cs.get_standstill());
        if let Some(CarControl(Ok(control))) = fresh(state, "carControl", now, 100) {
            // Openpilot curvature is right-positive; WorldView ego curvature is left-positive.
            z[2] = -control.get_current_curvature();
            z[3] = -control.get_actuators().ok()?.get_curvature();
        } else if v > 2. {
            // Hyundai CAN FD IMU yaw_rate is left-positive (CCW).
            z[2] = cs.get_yaw_rate() / v
        }
        z[60] = b(cs.get_left_blindspot());
        z[61] = b(cs.get_right_blindspot());
        if let Some(CarParams(Ok(cp))) = fresh(state, "carParams", now, 65000) {
            z[62] = b(cp.get_enable_bsm())
        }
        z[66] = b(cs.get_left_blinker());
        z[67] = b(cs.get_right_blinker());
        obs.t.mask[160] = true;
        let lanes = model.get_lane_lines().ok()?;
        let probs = model.get_lane_line_probs().ok()?;
        let edges = model.get_road_edges().ok()?;
        for (i, pair) in [1, 0, 2].into_iter().enumerate() {
            if lanes.len() <= pair + 1
                || probs.len() <= pair + 1
                || !(probs.get(pair) >= 0.65 && probs.get(pair + 1) >= 0.65)
            {
                continue;
            }
            let a = lanes.get(pair);
            let xs = a.get_x().ok()?;
            let l = a.get_y().ok()?;
            let r = lanes.get(pair + 1).get_y().ok()?;
            let n = l.len().min(r.len()).min(xs.len());
            if n < 10 {
                continue;
            }
            let w = r.get(0) - l.get(0);
            if !(2.6..=4.2).contains(&w) {
                continue;
            }
            let mut ok = true;
            let mut row = [0.; 56];
            for j in 0..10usize {
                let k = (n - 1) * j as u32 / 9;
                let h = (k + 1).min(n - 1);
                let u = h - 1;
                let dx = xs.get(h) - xs.get(u);
                let dy = (l.get(u) + r.get(u) - l.get(h) - r.get(h)) * 0.5;
                let angle = dy.atan2(dx);
                let center = (r.get(k) + l.get(k)) * 0.5;
                if j < 5 && edges.len() == 2 {
                    let le = edges.get(0).get_y().ok()?;
                    let re = edges.get(1).get_y().ok()?;
                    if k < le.len().min(re.len()) && (center < le.get(k) || center > re.get(k)) {
                        ok = false
                    }
                }
                row[j * 4..j * 4 + 4].copy_from_slice(&[
                    xs.get(k) + FRONT - 1.52,
                    -center,
                    angle.cos(),
                    angle.sin(),
                ]);
            }
            row[40] = w;
            let std = model.get_lane_line_stds().ok()?;
            row[55] = if std.len() > pair + 1 {
                std.get(pair).max(std.get(pair + 1))
            } else {
                1.
            };
            if ok {
                obs.t.lane[i] = row;
                obs.t.mask[i] = true
            }
        }
        let fix = match fresh(state, "gpsLocationExternal", now, 1000) {
            Some(GpsLocationExternal(Ok(g))) => Some(g),
            _ => match fresh(state, "gpsLocation", now, 1000) {
                Some(GpsLocation(Ok(g))) => Some(g),
                _ => None,
            },
        };
        if let (Some(g), Some(index)) = (fix, map) {
            if g.get_has_fix() && g.get_horizontal_accuracy() < 12. && g.get_speed() > 0.5 {
                obs.row = index.query(
                    &mut obs.t,
                    g.get_latitude(),
                    g.get_longitude(),
                    g.get_bearing_deg().into(),
                );
            }
        }
        let align = obs.align();
        obs.t.ego[63 + align as usize] = 1.;
        if let Some(RadarState(Ok(r))) = fresh(state, "radarState", now, 150) {
            for q in [r.get_lead_one(), r.get_lead_two()].into_iter().flatten() {
                if q.get_status() {
                    obs.agent(
                        q.get_d_rel() + FRONT,
                        q.get_y_rel(),
                        q.get_v_lead(),
                        q.get_v_lat(),
                        q.get_radar(),
                        1.,
                    );
                }
            }
        }
        for q in model.get_leads_v3().ok()?.iter() {
            let x = q.get_x().ok()?;
            let y = q.get_y().ok()?;
            let vx = q.get_v().ok()?;
            if x.len().min(y.len()).min(vx.len()) > 0 {
                obs.agent(
                    x.get(0) + FRONT - 1.52,
                    -y.get(0),
                    vx.get(0),
                    0.,
                    false,
                    q.get_prob(),
                )
            }
        }
        if let Some(LiveTracks(Ok(r))) = fresh(state, "liveTracks", now, 150) {
            for q in r.get_points().ok()?.iter().take(128) {
                if q.get_measured() {
                    let vy = q.get_yv_rel();
                    obs.agent(
                        q.get_d_rel() + FRONT,
                        q.get_y_rel(),
                        v + q.get_v_rel(),
                        if vy.is_finite() { vy } else { 0. },
                        true,
                        0.7,
                    )
                }
            }
        }
        let t = &mut obs.t;
        if let Some(NooAux(Ok(aux))) = fresh(state, "nooAux", now, 150) {
            let d = aux.get_stop_line_distance();
            let color = aux.get_light();
            // Bare or low-confidence stop-line detections without a traffic light
            // trigger phantom braking on empty/snowy roads; only emit nooAux
            // stop_line together with a confirmed light state (flashing-red dark
            // frames are held downstream in stabilize.rs, and carrotNavi signals
            // are populated separately below).
            if d.is_finite()
                && d > 0.
                && d < 150.
                && aux.get_stop_line_prob() >= 0.5
                && (1..=3).contains(&color)
            {
                t.element[0][0] = 1.;
                t.element[0][6] = d + FRONT;
                t.element[0][13] = aux.get_stop_line_prob();
                t.mask[128] = true;
                let l = &mut t.element[1];
                l[2] = 1.;
                l[6] = d + FRONT;
                l[match color {
                    1 => 8,
                    2 => 10,
                    _ => 9,
                }] = 1.;
                l[11] = aux.get_left_arrow_prob();
                l[13] = aux.get_light_prob();
                t.mask[129] = true;
            }
            let x = aux.get_crosswalk_distance();
            if matches!(color, 1 | 3)
                && t.mask[129]
                && x.is_finite()
                && x > 0.
                && aux.get_crosswalk_prob() > 0.5
            {
                t.mask[130] = true;
                t.element[2][1] = 1.;
                t.element[2][6] = x + FRONT;
                t.element[2][13] = aux.get_crosswalk_prob();
            }
        }
        let mut turn = None;
        if let Some(CarrotNavi(Ok(nav))) = fresh(state, "carrotNavi", now, 1000) {
            let g = nav.get_guidance_current().ok()?;
            if nav.get_connected() && g.get_meta().ok()?.get_present() && g.get_distance_m() >= 0 {
                turn = Some((
                    match g.get_turn_type() {
                        12 | 16 => 5,
                        13 | 19 => 6,
                        _ => 4,
                    },
                    g.get_distance_m() as f32,
                ));
            }
            let sig = nav.get_traffic_signal().ok()?;
            if !t.mask[129]
                && nav.get_connected()
                && sig.get_meta().ok()?.get_present()
                && sig.get_visible()
                && sig.get_distance_m() > 0
            {
                let d = sig.get_distance_m() as f32 + FRONT;
                if !t.mask[128] {
                    t.element[0][0] = 1.;
                    t.element[0][6] = d;
                    t.element[0][13] = 0.6;
                    t.mask[128] = true;
                }
                let l = &mut t.element[1];
                l[2] = 1.;
                l[6] = d;
                l[8] = b(sig.get_red_valid() && sig.get_red_on());
                l[10] = b(sig.get_green_valid() && sig.get_green_on());
                l[11] = b(sig.get_left_valid() && sig.get_left_on());
                l[13] = 0.6;
                t.mask[129] = true;
            }
        }
        if let Some(NavInstructionCarrot(Ok(nav))) = fresh(state, "navInstructionCarrot", now, 1500)
        {
            if turn.is_none() {
                let name = nav.get_maneuver_modifier().ok()?.to_str().ok()?;
                let d = nav.get_maneuver_distance();
                if d > 0. {
                    turn = Some((
                        if name.contains("left") {
                            5
                        } else if name.contains("right") {
                            6
                        } else {
                            4
                        },
                        d,
                    ))
                }
            }
            if t.mask[0] {
                t.lane[0][49] = nav.get_speed_limit().max(0.)
            }
        }
        if let Some(NooInput(Ok(input))) = fresh(state, "nooInput", now, 400) {
            let a = input.get_vector().ok()?;
            if a.len() >= 47 && a.get(45) > 0.5 {
                for j in 0..8 {
                    let row = &mut t.route[j];
                    row[0] = a.get((j * 2) as u32) * 50.;
                    row[1] = -a.get((j * 2 + 1) as u32) * 50.;
                    let k = if j == 7 { 6 } else { j };
                    let angle = -(a.get((2 * k + 3) as u32) - a.get((2 * k + 1) as u32))
                        .atan2(a.get((2 * k + 2) as u32) - a.get((2 * k) as u32));
                    row[2] = angle.cos();
                    row[3] = angle.sin();
                    let (kind, d) = turn.unwrap_or((4, 0.));
                    row[kind] = 1.;
                    row[8] = d;
                    row[11] = 1.;
                    t.mask[144 + j] = true;
                }
            }
        }
        if !t.mask[144] {
            if let Some((kind, d)) = turn {
                let q = &mut t.route[0];
                q[2] = 1.;
                q[kind] = 1.;
                q[8] = d;
                t.mask[144] = true
            }
        }
        Some(obs)
    }
    pub fn history(&mut self, old: &Tokens) {
        let t = &mut self.t;
        t.ego[6..60].copy_from_slice(&old.ego[..54]);
        for (i, a) in t.agent.iter_mut().enumerate() {
            if !t.mask[96 + i] {
                continue;
            }
            let mut best = 4.;
            let mut matched = None;
            for (j, z) in old.agent.iter().enumerate() {
                if old.mask[96 + j] {
                    let d = (a[0] - z[0] - 0.1 * (z[4] - t.ego[0])).hypot(a[1] - z[1] - 0.1 * z[5])
                        + 0.4 * (a[4] - z[4]).abs();
                    if d < best {
                        best = d;
                        matched = Some(z)
                    }
                }
            }
            if let Some(z) = matched {
                a[8..40].copy_from_slice(&z[..32]);
                a[48] = (z[48] + 0.1).min(5.)
            }
        }
    }
    pub fn pack(&self, session: u32, now: u64) -> Option<Vec<u8>> {
        self.pack_with_flags(session, now, 0)
    }
    /// Pack normalized FP16 WorldView tokens into the unified `WVU1` wire block (15,386 B)
    /// for standalone `WorldView-LS2` (`wvls2-1`).
    pub fn pack_wvu1(&self) -> Option<[u8; openpilot_jetlink::worldview_u1::BLOCK_BYTES]> {
        use openpilot_jetlink::worldview_u1 as u1;
        let t = &self.t;
        let mut halves = [0u16; u1::TOKEN_FLOATS];
        let mut idx = 0usize;
        let mut put = |x: f32, scale: f32| {
            halves[idx] = to_half(if x.is_finite() {
                (x / scale).clamp(-9., 9.)
            } else {
                f32::NAN
            });
            idx += 1;
        };
        for a in &t.lane {
            for (i, &x) in a.iter().enumerate() {
                put(
                    x,
                    match i {
                        0..=39 if i % 4 < 2 => 50.,
                        40 | 55 => 5.,
                        49 => 30.,
                        _ => 1.,
                    },
                )
            }
        }
        for a in &t.agent {
            for (i, &x) in a.iter().enumerate() {
                put(
                    x,
                    match i {
                        0..=39 => [50., 50., 1., 1., 30., 30., 5., 5.][i % 8],
                        45 | 46 | 48 => 5.,
                        _ => 1.,
                    },
                )
            }
        }
        for a in &t.element {
            for (i, &x) in a.iter().enumerate() {
                put(
                    x,
                    match i {
                        6 | 7 => 50.,
                        12 => 30.,
                        _ => 1.,
                    },
                )
            }
        }
        for a in &t.route {
            for (i, &x) in a.iter().enumerate() {
                put(
                    x,
                    match i {
                        0 | 1 => 50.,
                        8 => 500.,
                        9 => 5.,
                        10 => 3.,
                        _ => 1.,
                    },
                )
            }
        }
        for (i, &x) in t.ego.iter().enumerate() {
            put(
                x,
                if i < 60 {
                    [30., 4., 0.2, 0.2, 1., 4.][i % 6]
                } else {
                    1.
                },
            )
        }
        debug_assert_eq!(idx, u1::TOKEN_FLOATS);
        let mask: [bool; u1::MASK_COUNT] = t.mask[..u1::MASK_COUNT].try_into().ok()?;
        u1::pack_block(&halves, &mask)
    }
    pub fn pack_with_flags(&self, session: u32, now: u64, flags: u16) -> Option<Vec<u8>> {
        let mut p = Vec::with_capacity(wire::REQ);
        p.extend(b"WVW2");
        p.extend(2u16.to_le_bytes());
        p.extend(flags.to_le_bytes());
        p.extend(self.frame.to_le_bytes());
        p.extend(session.to_le_bytes());
        p.extend(self.time.to_le_bytes());
        p.extend(now.to_le_bytes());
        p.extend(self.hash.to_le_bytes());
        p.extend([self.align(), 0]);
        p.extend(200u16.to_le_bytes());
        p.extend(1000u16.to_le_bytes());
        let t = &self.t;
        p.extend([
            (t.ego[60] > 0.5) as u8 + 2 * (t.ego[61] > 0.5) as u8 + 4 * (t.ego[62] > 0.5) as u8,
            0,
        ]);
        p.extend(16234u32.to_le_bytes());
        p.extend([0; 4]);
        let mut put = |x: f32, scale: f32| {
            p.extend(
                to_half(if x.is_finite() {
                    (x / scale).clamp(-9., 9.)
                } else {
                    f32::NAN
                })
                .to_le_bytes(),
            )
        };
        for a in &t.lane {
            for (i, &x) in a.iter().enumerate() {
                put(
                    x,
                    match i {
                        0..=39 if i % 4 < 2 => 50.,
                        40 | 55 => 5.,
                        49 => 30.,
                        _ => 1.,
                    },
                )
            }
        }
        for a in &t.agent {
            for (i, &x) in a.iter().enumerate() {
                put(
                    x,
                    match i {
                        0..=39 => [50., 50., 1., 1., 30., 30., 5., 5.][i % 8],
                        45 | 46 | 48 => 5.,
                        _ => 1.,
                    },
                )
            }
        }
        for a in &t.element {
            for (i, &x) in a.iter().enumerate() {
                put(
                    x,
                    match i {
                        6 | 7 => 50.,
                        12 => 30.,
                        _ => 1.,
                    },
                )
            }
        }
        for a in &t.route {
            for (i, &x) in a.iter().enumerate() {
                put(
                    x,
                    match i {
                        0 | 1 => 50.,
                        8 => 500.,
                        9 => 5.,
                        10 => 3.,
                        _ => 1.,
                    },
                )
            }
        }
        for (i, &x) in t.ego.iter().enumerate() {
            put(
                x,
                if i < 60 {
                    [30., 4., 0.2, 0.2, 1., 4.][i % 6]
                } else {
                    1.
                },
            )
        }
        p.extend([0; 1024]);
        p.extend(t.mask.map(u8::from));
        let crc = wire::checksum(&p);
        p[52..56].copy_from_slice(&crc.to_le_bytes());
        wire::valid(&p, session, now).then_some(p)
    }
}
#[test]
fn packet() {
    let mut x = Observation::default();
    x.t.ego[0] = 30.;
    x.t.mask[160] = true;
    x.t.lane[0][1] = 50.;
    let p = x.pack(42, 10).unwrap();
    assert_eq!(p.len(), 16290);
    // Independent fixture from Jetlink .101 pack_wv_req.
    assert_eq!(wire::checksum(&p), 0xd7afbbec);
    assert_eq!(&p[14968..14970], &[0, 60]);
    assert_eq!(&p[58..60], &[0, 60]);
    assert_eq!(p[16288], 1);
    assert!(!wire::valid(&p, 41, 10));
    assert!(!wire::valid(&p, 42, 150000001));
    x.t.ego[0] = f32::NAN;
    assert!(x.pack(42, 10).is_none());
}

#[test]
fn noo_aux_bare_or_low_prob_stop_line_is_ignored() {
    use openpilot_cereal::log_capnp::event;
    use openpilot_messaging::state::State;

    fn msg(ns: u64, f: impl FnOnce(event::Builder)) -> Vec<u8> {
        let mut m = capnp::message::Builder::new_default();
        let mut root = m.init_root::<event::Builder>();
        root.set_valid(true);
        root.set_log_mono_time(ns);
        f(root);
        capnp::serialize::write_message_to_words(&m)
    }

    let build_state = |stop_d: f32,
                       stop_p: f32,
                       light: u8,
                       light_p: f32,
                       xwalk_d: f32,
                       xwalk_p: f32|
     -> State {
        let mut st = State::new(&["carState", "modelV2", "nooAux"], Default::default()).unwrap();
        let now = 1_000_000_000u64;
        let messages = [
            msg(now, |e| {
                let mut cs = e.init_car_state();
                cs.set_can_valid(true);
                cs.set_v_ego(10.0);
            }),
            msg(now, |e| {
                e.init_model_v2().set_frame_id(1);
            }),
            msg(now, |e| {
                let mut a = e.init_noo_aux();
                a.set_stop_line_distance(stop_d);
                a.set_stop_line_prob(stop_p);
                a.set_light(light);
                a.set_light_prob(light_p);
                a.set_crosswalk_distance(xwalk_d);
                a.set_crosswalk_prob(xwalk_p);
            }),
        ];
        st.update(now as f64 / 1e9, &messages).unwrap();
        st
    };

    let now = 1_020_000_000u64;
    // Case 1: High-prob bare stop_line + crosswalk with light == 0 -> MUST NOT emit either.
    let st_bare = build_state(18.0, 0.98, 0, 0.0, 25.0, 0.90);
    let obs_bare = Observation::read(&st_bare, now, None).unwrap();
    assert!(!obs_bare.t.mask[128], "bare stop_line without light must be suppressed");
    assert!(!obs_bare.t.mask[129]);
    assert!(!obs_bare.t.mask[130], "bare crosswalk without red/yellow signal must be suppressed");

    // Case 2: Low-prob stop_line even with red light -> neither stop_line, light, nor crosswalk.
    let st_low = build_state(18.0, 0.30, 1, 0.90, 25.0, 0.90);
    let obs_low = Observation::read(&st_low, now, None).unwrap();
    assert!(!obs_low.t.mask[128], "low-prob stop_line must be suppressed");
    assert!(!obs_low.t.mask[129]);
    assert!(!obs_low.t.mask[130], "crosswalk without valid mask[129] must be suppressed");

    // Case 3: Green light (color == 2) with crosswalk -> stop_line + light emit, crosswalk suppressed.
    let st_green = build_state(18.0, 0.85, 2, 0.92, 25.0, 0.90);
    let obs_green = Observation::read(&st_green, now, None).unwrap();
    assert!(obs_green.t.mask[128]);
    assert!(obs_green.t.mask[129]);
    assert!(!obs_green.t.mask[130], "crosswalk on green light must be suppressed");

    // Case 4: Confirmed stop_line (>= 0.5) WITH red light (color == 1) + crosswalk -> all three emit.
    let st_red = build_state(18.0, 0.85, 1, 0.92, 25.0, 0.90);
    let obs_red = Observation::read(&st_red, now, None).unwrap();
    assert!(obs_red.t.mask[128], "confirmed red-light stop_line must emit");
    assert!(obs_red.t.mask[129], "confirmed red light must emit");
    assert!(obs_red.t.mask[130], "crosswalk with confirmed red light must emit");
    assert_eq!(obs_red.t.element[1][8], 1.0);
}
