//! carrot's Jetson Parallax payload (`jetlink/parallax_wire.py`, V4.4.7): the
//! pinned Springbock + Parallax graph on Jetlink v2 with motion, side camera,
//! sound and NOO map values behind the 12 driving scalars, and a compact reply.
//! The policy itself runs on the Jetson.
use crate::{model_spec::ModelSpec, noo_readout, Error};
use openpilot_mapsd::output::MAP_BYTES;
use openpilot_usbgpu::library::Library;
use sha2::{Digest, Sha256};
use std::collections::BTreeMap;

/// The head in both signed packages, and `modelV2.parallaxHead` while it answers.
pub const HEAD: &str = "V4.4.7";
pub const MODEL_SHA: &str = "74830595ed4276e9b897b3a38bb214f93fa58e684e1d1ccd3ee47241813e8be9";
/// The whole graph contract, as canonical JSON.
pub const SPEC_SHA: &str = "50f643820370cb61799f1c871b71ee3753ba517cc5e00a5813b1065a84cd2900";
pub const MISMATCH: &str =
    "Jetson Parallax profile mismatch. Update and restart both devices while parked.";

/// Mode, speed, curvature, signals, then frame id and timestamp in 16-bit limbs.
const HEADER: usize = 10;
/// Two uint8 luma pixels per float32 (every uint16 is exact).
const SIDE: usize = HEADER + 1;
pub const SIDE_BYTES: usize = 2 * 80 * 80;
const MEL: usize = SIDE + SIDE_BYTES / 2;
pub const STEPS: usize = 16;
pub const MELS: usize = 128;
const MASK: usize = MEL + STEPS * MELS;
/// One `motion` sample; all zero makes the Jetson restart its history.
pub const MOTION: usize = MASK + STEPS;
const SPEED: usize = MOTION;
const ROUTE: usize = SPEED + 1;
const COMMAND: usize = ROUTE + 4;
const PIXELS: usize = COMMAND + COMMANDS;
const COMMANDS: usize = crate::model_spec::NAVIGATION_FLOATS;
/// The driving scalars before the Parallax values.
pub const SCALARS: usize = 12;

/// The reply: the graph's driving prefix, mode/acceleration/curvature/stop,
/// then the scene for the screen.
pub const PREFIX: usize = 2066;
pub const ACTION_END: usize = PREFIX + 4;
pub const SCENE: usize = 144;
pub const REPLY: usize = ACTION_END + SCENE;
/// carrot `READY_OBSERVATION`: a forecast for mode 3's gray standby, never an action.
pub const READY: u8 = 6;

/// Which signed Jetson package this boot runs. Both ends must name the same.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Profile {
    Standard,
    NooV8,
}
impl Profile {
    pub fn capability(self) -> &'static str {
        match self {
            Self::Standard => "carrot_parallax_v447_ready1",
            Self::NooV8 => "carrot_springbock_noo_v8_px447_ready1",
        }
    }
    pub fn from_capability(name: &str) -> Option<Self> {
        [Self::Standard, Self::NooV8]
            .into_iter()
            .find(|profile| profile.capability() == name)
    }
    /// Floats behind the scalars between modeld and jetlinkd.
    pub fn floats(self) -> usize {
        match self {
            Self::Standard => MOTION,
            Self::NooV8 => PIXELS + MAP_BYTES / 2,
        }
    }
}

/// The Parallax package frozen for this boot (`Library::freeze_boot`).
pub fn boot_profile(library: &Library) -> Option<Profile> {
    library.parallax_profile().ok()??;
    Some(if library.noo_v8().ok()? {
        Profile::NooV8
    } else {
        Profile::Standard
    })
}
/// Carrot Cruise is set to one of the Parallax modes now.
pub fn requested() -> bool {
    openpilot_params::Params::for_runtime()
        .and_then(|params| params.get("CarrotCruiseMode"))
        .ok()
        .flatten()
        .is_some_and(|value| matches!(value.trim_ascii(), b"1" | b"2" | b"3"))
}

pub fn validate(spec: &ModelSpec) -> Result<(), Error> {
    let Ok(serde_json::Value::Object(fields)) = serde_json::to_value(spec) else {
        return Err(Error::Contract(MISMATCH));
    };
    let sorted: BTreeMap<_, _> = fields.into_iter().collect();
    let digest = format!("{:x}", Sha256::digest(serde_json::to_vec(&sorted)?));
    if spec.sha256 != MODEL_SHA || digest != SPEC_SHA {
        return Err(Error::Contract(MISMATCH));
    }
    Ok(())
}

pub struct Motion {
    /// 0 history only, 1 speed, 2 speed and steering, `READY` a speed forecast.
    pub mode: u8,
    pub speed: f64,
    pub curvature: f64,
    pub blinkers: [bool; 2],
    pub blindspots: [bool; 2],
    pub frame: u32,
    pub timestamp_eof: u64,
}
impl Motion {
    pub fn sample(&self) -> Vec<f32> {
        let mut sample = vec![0.; MOTION];
        let signals = u8::from(self.blinkers[0])
            + 2 * u8::from(self.blinkers[1])
            + 4 * u8::from(self.blindspots[0])
            + 8 * u8::from(self.blindspots[1]);
        sample[..4].copy_from_slice(&[
            f32::from(self.mode),
            self.speed as f32,
            self.curvature as f32,
            f32::from(signals),
        ]);
        for (slot, shift) in sample[4..6].iter_mut().zip([16, 0]) {
            *slot = limb(u64::from(self.frame) >> shift);
        }
        for (slot, shift) in sample[6..HEADER].iter_mut().zip([48, 32, 16, 0]) {
            *slot = limb(self.timestamp_eof >> shift);
        }
        sample
    }
}
fn limb(value: u64) -> f32 {
    f32::from((value & 0xffff) as u16)
}
fn pairs(values: &mut [f32], bytes: &[u8]) {
    for (value, pair) in values.iter_mut().zip(bytes.chunks_exact(2)) {
        *value = f32::from(u16::from_le_bytes([pair[0], pair[1]]));
    }
}

/// Left then right 80x80 luma strip.
pub fn add_side(sample: &mut [f32], strips: &[u8; SIDE_BYTES]) {
    sample[HEADER] = 1.;
    pairs(&mut sample[SIDE..MEL], strips);
}
/// Log-mel steps and which of them hold no alert sound of our own.
pub fn add_sound(sample: &mut [f32], mel: &[[f32; MELS]; STEPS], heard: &[bool; STEPS]) {
    for (step, (row, &ok)) in mel.iter().zip(heard).enumerate() {
        if ok {
            sample[MEL + step * MELS..][..MELS].copy_from_slice(row);
            sample[MASK + step] = 1.;
        }
    }
}

/// The route map of this frame, usable until `expires_ns` (monotonic).
#[derive(Clone)]
pub struct NooMap {
    pub route: u64,
    pub image: Vec<u8>,
    pub expires_ns: u64,
}
/// The camera frame the NOO v8 readout belongs to.
pub struct NooFrame {
    pub frame: u32,
    pub timestamp_eof: u64,
    pub speed: f64,
    pub curvature: f64,
    pub map: Option<NooMap>,
}
/// What modeld adds for a Parallax graph. No `sample` restarts the Jetson's
/// Parallax history, no `noo` the readout's.
#[derive(Default)]
pub struct Input {
    pub sample: Option<Vec<f32>>,
    pub noo: Option<NooFrame>,
}

/// `Navigation.pack`: the maneuver and map of this frame, and the readout's
/// view of them.
fn pack_noo(
    values: &mut [f32],
    noo: &NooFrame,
    command: &[f32; COMMANDS],
    now_ns: u64,
) -> noo_readout::Frame {
    let mut frame = noo_readout::Frame {
        id: noo.frame,
        timestamp: noo.timestamp_eof,
        speed: noo.speed,
        curvature: noo.curvature,
        command: None,
    };
    values[SPEED] = noo.speed as f32;
    values[COMMAND..PIXELS].copy_from_slice(command);
    let Some(map) = noo
        .map
        .as_ref()
        .filter(|map| map.route != 0 && now_ns < map.expires_ns && map.image.len() == MAP_BYTES)
    else {
        return frame;
    };
    for (slot, shift) in values[ROUTE..COMMAND].iter_mut().zip([48, 32, 16, 0]) {
        *slot = limb(map.route >> shift);
    }
    pairs(&mut values[PIXELS..], &map.image);
    let (distance, maneuvers) = command.split_last().expect("47 values");
    let mut set = (0..maneuvers.len()).filter(|&i| maneuvers[i] != 0.);
    if let (Some(only), None) = (set.next(), set.next()) {
        // Slots 10 and 15: right and left turn.
        if matches!(only, 10 | 15)
            && maneuvers[only] == 1.
            && (0. ..=1.).contains(distance)
            && map.image.iter().any(|&pixel| pixel != 0)
        {
            frame.command = Some(only);
        }
    }
    frame
}

/// Appends the Parallax values to the packed scalars.
pub fn pack(
    packed: &mut Vec<f32>,
    profile: Profile,
    input: Input,
    command: &[f32; COMMANDS],
    now_ns: u64,
) -> Result<Option<noo_readout::Frame>, Error> {
    let start = packed.len();
    packed.resize(start + profile.floats(), 0.);
    let values = &mut packed[start..];
    if let Some(sample) = input.sample {
        if sample.len() != MOTION {
            return Err(Error::Contract("Parallax sample size"));
        }
        values[..MOTION].copy_from_slice(&sample);
    }
    Ok(match (profile, &input.noo) {
        (Profile::NooV8, Some(noo)) => Some(pack_noo(values, noo, command, now_ns)),
        _ => None,
    })
}

/// `compact_noo`: the USB payload carries the map as bytes, and only with a
/// route. Returns the floats to send and the map.
pub fn compact(packed: &[f32], profile: Profile) -> Result<(&[f32], Vec<u8>), Error> {
    if profile == Profile::Standard {
        return Ok((packed, Vec::new()));
    }
    let (values, image) = packed.split_at(SCALARS + PIXELS);
    if values[SCALARS + ROUTE..SCALARS + COMMAND]
        .iter()
        .all(|&limb| limb == 0.)
    {
        if image.iter().any(|&pair| pair != 0.) {
            return Err(Error::Contract("NOO pixels without route"));
        }
        return Ok((values, Vec::new()));
    }
    let mut bytes = Vec::with_capacity(MAP_BYTES);
    for &pair in image {
        if !(0. ..=65535.).contains(&pair) || pair.fract() != 0. {
            return Err(Error::Contract("NOO pixel pair"));
        }
        bytes.extend((pair as u16).to_le_bytes());
    }
    Ok((values, bytes))
}

/// `modelV2.nooReadout.readyForecast`, of the frame before.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ReadyForecast {
    pub source_frame: u32,
    pub source_eof: u64,
    pub accel: f32,
    pub speed3: f32,
    pub speed5: f32,
}

/// What the Jetson's policy answered for one frame.
#[derive(Clone, Debug)]
pub struct Reply {
    pub mode: f32,
    pub acceleration: f32,
    pub curvature: f32,
    pub stop: f32,
    pub scene: [f32; SCENE],
    pub noo: Option<noo_readout::Corrections>,
}
impl Reply {
    pub fn read(row: &[f32], noo: Option<noo_readout::Corrections>) -> Result<Self, Error> {
        let (Some(&[mode, acceleration, curvature, stop]), Some(Ok(scene))) = (
            row.get(PREFIX..ACTION_END),
            row.get(ACTION_END..REPLY).map(<[f32; SCENE]>::try_from),
        ) else {
            return Err(Error::Contract("Jetson Parallax reply size"));
        };
        Ok(Self {
            mode,
            acceleration,
            curvature,
            stop,
            scene,
            noo,
        })
    }

    /// carrot `parallax/ready.py`: the forecast in a `READY` answer to this frame.
    pub fn ready(&self, frame: u32, eof: u64) -> Option<ReadyForecast> {
        let [accel, speed3, speed5, ref limbs @ ..] = self.scene;
        let limbs = &limbs[..6];
        if self.mode != f32::from(READY)
            || !(-3.5..=2.).contains(&accel)
            || !(0. ..=80.).contains(&speed3)
            || !(0. ..=80.).contains(&speed5)
            || !limbs
                .iter()
                .all(|v| (0. ..=65535.).contains(v) && v.fract() == 0.)
        {
            return None;
        }
        let join = |parts: &[f32]| parts.iter().fold(0, |all, &v| (all << 16) | v as u64);
        let (source_frame, source_eof) = (join(&limbs[..2]) as u32, join(&limbs[2..]));
        (source_frame.checked_add(1) == Some(frame)
            && (1..100_000_000).contains(&eof.saturating_sub(source_eof)))
        .then_some(ReadyForecast {
            source_frame,
            source_eof,
            accel,
            speed3,
            speed5,
        })
    }
}

/// `warm_parallax`: one contiguous synthetic sequence reaches the policy's
/// first prediction before modeld connects, then clears it again.
pub fn warm(
    mut infer: impl FnMut(u32, &[f32], bool) -> Result<Vec<f32>, Error>,
) -> Result<(), Error> {
    let mut packed = vec![0.; SCALARS + Profile::NooV8.floats()];
    packed[8] = 1.;
    packed[10..SCALARS].copy_from_slice(&[0.48, 0.375]);
    for frame in 0..36 {
        let mut sample = Motion {
            mode: 2,
            speed: 6.,
            curvature: 0.,
            blinkers: [false; 2],
            blindspots: [false; 2],
            frame,
            timestamp_eof: 1_000_000_000 + 50_000_000 * u64::from(frame),
        }
        .sample();
        add_side(&mut sample, &[0; SIDE_BYTES]);
        packed[SCALARS..SCALARS + MOTION].copy_from_slice(&sample);
        infer(frame, &packed, frame == 0)?;
    }
    packed.fill(0.);
    let cleared = infer(36, &packed, true)?;
    if cleared
        .get(PREFIX..)
        .is_none_or(|tail| tail.iter().any(|&value| value != 0.))
    {
        return Err(Error::Contract(
            "Parallax warmup did not clear its prediction",
        ));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{adapter::Adapter, session_contract::SessionContract, wire::Version, Deadline};

    fn spec() -> serde_json::Value {
        serde_json::from_slice(include_bytes!(
            "../../../../openpilot/selfdrive/modeld/model_catalog/parallax.json"
        ))
        .unwrap()
    }
    fn digest(floats: &[f32], tail: &[u8]) -> String {
        let mut hash = Sha256::new();
        for value in floats {
            hash.update(value.to_le_bytes());
        }
        hash.update(tail);
        format!("{:x}", hash.finalize())
    }
    fn sample() -> Vec<f32> {
        let mut sample = Motion {
            mode: 2,
            speed: 13.25,
            curvature: -0.0125,
            blinkers: [true, false],
            blindspots: [false, true],
            frame: 0x1234_5678,
            timestamp_eof: 0x0123_4567_89ab_cdef,
        }
        .sample();
        add_side(&mut sample, &std::array::from_fn(|i| (i * 31 + 7) as u8));
        let mel = std::array::from_fn(|i| std::array::from_fn(|j| i as f32 - j as f32 * 0.25));
        add_sound(&mut sample, &mel, &std::array::from_fn(|i| i % 3 != 0));
        sample
    }

    /// Digests of carrot's parallax_wire.py on the same values.
    #[test]
    fn payloads_are_the_python_bytes() {
        let sample = sample();
        assert_eq!(
            digest(&sample, &[]),
            "77aa4849ce7ed206cd14587307343daf0c949f4f0df0ecdb22e571802741debf"
        );
        let mut command = [0.; COMMANDS];
        command[10] = 1.;
        command[46] = 0.3;
        let input = |route: u64| Input {
            sample: Some(sample.clone()),
            noo: Some(NooFrame {
                frame: 0x1234_5678,
                timestamp_eof: 0x0123_4567_89ab_cdef,
                speed: 13.25,
                curvature: -0.0125,
                map: Some(NooMap {
                    route,
                    image: (0..MAP_BYTES).map(|i| (i * 7 + 3) as u8).collect(),
                    expires_ns: 1000,
                }),
            }),
        };
        let packed = |input, now| {
            let mut packed: Vec<f32> = (0..SCALARS).map(|i| i as f32).collect();
            let frame = pack(&mut packed, Profile::NooV8, input, &command, now).unwrap();
            (packed, frame.unwrap().command)
        };
        let route = 0xfeed_face_1234_5678;
        let (values, turn) = packed(input(route), 999);
        let (floats, map) = compact(&values, Profile::NooV8).unwrap();
        assert_eq!((turn, floats.len() * 4 + map.len()), (Some(10), 99692));
        assert_eq!(
            digest(floats, &map),
            "14e3a8f3ceed1a9a6ec7a3baa802d8c792c627c64417c5a8e71ba12f4a3637de"
        );
        // An expired map leaves the maneuver but neither route nor pixels.
        let (values, turn) = packed(input(route), 1000);
        let (floats, map) = compact(&values, Profile::NooV8).unwrap();
        assert_eq!((turn, map.len()), (None, 0));
        assert_eq!(
            digest(floats, &map),
            "4ca04de5fda1d9ed6d82a06d8cfe6890b7d1c5d447a7745f53db036145ae0c02"
        );
        let mut stray = values;
        *stray.last_mut().unwrap() = 1.;
        assert!(compact(&stray, Profile::NooV8).is_err());
    }

    #[test]
    fn the_pinned_graph_needs_an_agreed_package_on_protocol_2() {
        let open = |raw, version, profile| SessionContract::with_parallax(raw, version, profile);
        for profile in [Profile::Standard, Profile::NooV8] {
            assert_eq!(
                Profile::from_capability(profile.capability()),
                Some(profile)
            );
            let digits = HEAD.trim_start_matches('V').replace('.', "");
            assert!(profile.capability().ends_with(&format!("{digits}_ready1")));
            let session = open(spec(), Version::V2, Some(profile)).unwrap();
            assert_eq!(session.packed_count(), SCALARS + profile.floats());
            assert_eq!(session.output_count(), REPLY);
            assert_eq!(session.navigation(), profile == Profile::NooV8);
            assert!(open(spec(), Version::V3, Some(profile)).is_err());
        }
        // V4.4.6 on the other end names another capability.
        assert_eq!(Profile::from_capability("carrot_parallax_v446_ready1"), None);
        assert!(open(spec(), Version::V2, None).is_err());
        let mut changed = spec();
        changed["output_slices"]["pad"] = serde_json::json!([18450, 18453]);
        assert!(open(changed, Version::V2, Some(Profile::Standard)).is_err());
        // Another graph ignores the package and keeps its own sizes.
        let n16: serde_json::Value =
            serde_json::from_slice(include_bytes!("../data/n16.json")).unwrap();
        let other = open(n16, Version::V2, Some(Profile::NooV8)).unwrap();
        assert_eq!(other.parallax, None);
        assert_eq!(other.output_count(), other.spec.output_count().unwrap());
    }

    #[test]
    fn a_ready_answer_is_the_forecast_of_the_frame_before() {
        let mut row = vec![0.; REPLY];
        row[PREFIX] = f32::from(READY);
        // Frame 65536, timestamp 1.
        row[ACTION_END..ACTION_END + 9].copy_from_slice(&[-3.5, 0., 80., 1., 0., 0., 0., 0., 1.]);
        let ready = |row: &[f32], frame, eof| Reply::read(row, None).unwrap().ready(frame, eof);
        let forecast = ready(&row, 65537, 50_000_001).unwrap();
        assert_eq!((forecast.source_frame, forecast.source_eof), (65536, 1));
        assert_eq!(
            (forecast.accel, forecast.speed3, forecast.speed5),
            (-3.5, 0., 80.)
        );
        for (frame, eof) in [
            (65537, 1),
            (65537, 0),
            (65537, 100_000_001),
            (65536, 2),
            (65538, 2),
        ] {
            assert!(ready(&row, frame, eof).is_none(), "{frame} {eof}");
        }
        for (index, bad) in [
            (0, 2.01),
            (0, f32::NAN),
            (1, -0.01),
            (2, 80.01),
            (3, 0.5),
            (4, 65536.),
            (5, -1.),
            (8, f32::INFINITY),
        ] {
            let mut broken = row.clone();
            broken[ACTION_END + index] = bad;
            assert!(ready(&broken, 65537, 2).is_none(), "{index} {bad}");
        }
        row[PREFIX] = 2.;
        assert!(ready(&row, 65537, 2).is_none());
    }

    #[test]
    fn a_reply_carries_the_driving_outputs_and_the_candidate() {
        let session = SessionContract::with_parallax(spec(), Version::V2, Some(Profile::Standard));
        let mut adapter = Adapter::for_spec(&session.unwrap().spec).unwrap();
        let mut row = vec![0.01; REPLY];
        row[2062..2064].copy_from_slice(&[0.25, -0.5]);
        row[PREFIX..ACTION_END].copy_from_slice(&[2., -0.75, 0.002, 1.]);
        let deadline = Deadline::after(std::time::Duration::from_secs(5)).unwrap();
        let prediction = adapter.parse(&row, deadline).unwrap();
        assert_eq!(prediction.direct_action, Some([0.25, -0.5]));
        let reply = Reply::read(&row, None).unwrap();
        assert_eq!(
            [reply.mode, reply.acceleration, reply.curvature, reply.stop],
            [2., -0.75, 0.002, 1.]
        );
        assert!(Reply::read(&row[..REPLY - 1], None).is_err());
        assert!(adapter.parse(&row[..REPLY - 1], deadline).is_err());
    }

    /// Answers each frame with its frame id and the mode it was asked for.
    struct Jetson(SessionContract);
    impl crate::owner::Backend for Jetson {
        fn session_contract(&self) -> &SessionContract {
            &self.0
        }
        fn connect(&mut self) -> Result<crate::contract::Identity, Error> {
            Ok(Default::default())
        }
        fn infer(
            &mut self,
            frame: u32,
            _: &[u8],
            packed: &[f32],
            _: Deadline,
            _: bool,
        ) -> Result<Vec<f32>, Error> {
            let mut row = vec![0.; REPLY];
            row[0] = frame as f32;
            row[PREFIX] = packed[SCALARS];
            Ok(row)
        }
        fn dead(&self) -> bool {
            false
        }
        fn close(&mut self) {}
    }

    #[test]
    fn modeld_and_jetlinkd_share_the_package_and_its_sizes() {
        let folder = tempfile::tempdir().unwrap();
        for profile in [Profile::Standard, Profile::NooV8] {
            let path = folder.path().join(profile.capability());
            let session = SessionContract::with_parallax(spec(), Version::V2, Some(profile));
            let mut server = crate::owner::Server::spawn(Jetson(session.unwrap()), &path).unwrap();
            while !server.ready.load(std::sync::atomic::Ordering::Acquire) {
                std::thread::yield_now();
            }
            let mut client = crate::rpc::ProxyClient::connect(&path).unwrap();
            assert_eq!(client.session.parallax, Some(profile));
            let mut packed = vec![0.; client.session.packed_count()];
            packed[SCALARS..SCALARS + MOTION].copy_from_slice(&sample());
            let warped = vec![0; crate::contract::WARPED_BYTES];
            for frame in 1..3 {
                let budget = std::time::Duration::from_millis(140);
                let deadline = Deadline::after(budget).unwrap();
                let row = client
                    .infer(frame, &warped, &packed, deadline, false)
                    .unwrap();
                assert_eq!((row[0], row[PREFIX]), (frame as f32, 2.));
            }
            client.close();
            server.stop(std::time::Duration::from_secs(5)).unwrap();
        }
    }

    #[test]
    fn the_warmup_reaches_a_prediction_and_ends_cleared() {
        let mut frames = Vec::new();
        warm(|frame, packed, reset| {
            frames.push((frame, reset, packed[SCALARS]));
            Ok(vec![0.; REPLY])
        })
        .unwrap();
        assert_eq!(frames.len(), 37);
        assert_eq!((frames[0], frames[1]), ((0, true, 2.), (1, false, 2.)));
        assert_eq!(frames[36], (36, true, 0.));
        let uncleared = warm(|_, _, _| Ok(vec![1.; REPLY]));
        assert!(uncleared.is_err());
    }
}
