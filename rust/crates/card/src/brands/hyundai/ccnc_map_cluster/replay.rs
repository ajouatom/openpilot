//! Set CCNC_REPLAY_LOG_DIR to a directory of seg-N.rlog.zst files.
//! Run ccnc_route_replay (4..17) or ccnc_close_front_replay (83..85) with --ignored --nocapture.
//! Run ccnc_stopped_front_replay (30) to check FF on the wire during model speed bias.
//! Set CCNC_REPLAY_TRACE to print per-frame slot values for baseline comparisons.

use super::{Input, SLOT_FIELDS};
use crate::{
    brands::hyundai::{
        bus::CanBus,
        canfd_cluster::{self, ClusterInput, ClusterMessages, ClusterState},
        cluster_extras::ExtrasInput,
        cluster_hud::HudInput,
        controller_model::Model,
        flags,
        wire::{CanWriter, Values},
    },
    core::ApplyInput,
};
use ccnc_map::input::framing;
use openpilot_can::dbc::Message;
use openpilot_carrot_state::lane_marking::{self, Paint};
use openpilot_cereal::{car_capnp::car_state::GearShifter, log_capnp::event};
use openpilot_messaging::state::{Options, State};
use std::{collections::BTreeMap, error::Error, fs::File, path::PathBuf};

type Result<T> = std::result::Result<T, Box<dyn Error>>;
const TOPICS: [&str; 7] = [
    "carState",
    "carControl",
    "radarState",
    "modelV2",
    "livePose",
    "liveTracks",
    lane_marking::SERVICE,
];
const ADDRESS: u32 = 0x162;

fn signals(dbc: &Message, bytes: &[u8]) -> Result<Values> {
    dbc.signals
        .iter()
        .map(|signal| {
            Ok((
                signal.name.as_str().into(),
                signal.physical(&signal.raw(bytes)?)?,
            ))
        })
        .collect()
}

fn slots(values: &Values) -> [u8; 5] {
    SLOT_FIELDS.map(|[_, _, code]| values[code] as u8)
}

fn positions(values: &Values) -> [(u8, f64, f64); 5] {
    SLOT_FIELDS.map(|[x, y, detect]| (values[detect] as u8, values[x], values[y]))
}

fn event_at<'a>(state: &'a State, name: &str, now: u64) -> Option<event::Reader<'a>> {
    let topic = state.topic(name).ok()?;
    (topic.seen && now >= topic.log_mono_time).then(|| topic.event().ok())?
}

fn replay_next(
    state: &State,
    cluster: &mut ClusterState,
    writer: &mut CanWriter,
    template: &Values,
    now: u64,
    frame: u32,
    fresh: &mut [u64; 3],
) -> Result<Option<Values>> {
    let Some(event::Which::CarState(car)) =
        event_at(state, "carState", now).and_then(|e| e.which().ok())
    else {
        return Ok(None);
    };
    let Some(event::Which::CarControl(control)) =
        event_at(state, "carControl", now).and_then(|e| e.which().ok())
    else {
        return Ok(None);
    };
    let car = car?;
    let control = control?;
    let model = match event_at(state, "modelV2", now).and_then(|e| e.which().ok()) {
        Some(event::Which::ModelV2(model)) => Some(model?),
        _ => None,
    };
    let radar = match event_at(state, "radarState", now).and_then(|e| e.which().ok()) {
        Some(event::Which::RadarState(radar)) => Some(radar?),
        _ => None,
    };
    let display = ApplyInput {
        control,
        now_ns: now,
        subscribers: Some(state),
        initialized: true,
        lateral_ready: true,
        impact_reboot: false,
        vision: None,
        monotonic_ns: now,
        model,
        radar,
    };
    let model = Model::read(model, radar)?;
    let gear = car.get_gear_shifter()?;
    let markings = if gear == GearShifter::Drive {
        event_at(state, lane_marking::SERVICE, now)
            .map_or([None; 2], |event| lane_marking::read(event, now))
    } else {
        [None; 2]
    };
    let map = Input::from_card(&display, car, gear, model.leads.first());
    fresh[0] += u64::from(map.radar.tracks.is_some());
    fresh[1] += u64::from(map.model.is_some());
    fresh[2] += u64::from(map.radar.motion.yaw.is_some());
    let input = ClusterInput {
        bus: CanBus::with_offset(0, false, 1),
        flags: flags::CAMERA_SCC,
        hud: HudInput {
            frame,
            dm_alert: 0,
            enabled: control.get_enabled(),
            active: control.get_lat_active(),
            main_enabled: false,
            lat_enabled: false,
            nav_active: false,
            navi_available: false,
            hdp_use: 0,
            set_speed: 0.,
            gap: 0.,
            lead_visible: false,
            lead_distance: 0.,
            paddle: false,
            paddle_mode: 0,
            hda_mode: 0.,
            steering_angle: 0.,
            soft_hold: 0,
            trailer: false,
            lane_check: 0,
            lane_lines: [0; 2],
            stock_lane_lines: None,
            lane_visible: [false; 2],
            lane_depart: [false; 2],
            change_available: [false; 2],
            blindspot: [false; 2],
            blinker: [false; 2],
            desire: 0,
            standstill: car.get_standstill(),
            ccnc: Default::default(),
        },
        main_mode: false,
        acc_mode: 0.,
        speed: f64::from(car.get_v_ego()),
        stopping: false,
        interlock: false,
        button_name: "",
        lane_changing: 0,
        lane_markings: markings,
        corner_radar: 0,
        debug: 0,
        leads: &model.leads,
        path: (&model.x, &model.y),
        hud_lateral: None,
        lane_warnings: [false; 2],
        scc_main_ready: false,
        set_kph: 0.,
        v_ego_cluster: 0.,
        metric: true,
        front_radar_side: 1,
        side_leads: model.sides,
        ccnc_map: Some(map),
        extras: &ExtrasInput {
            display: false,
            probe: None,
            nav: None,
            v_ego_kph: 0.,
            set_kph: 0.,
            cruise: false,
            fcw: false,
            lane_y: None,
            lane_probs: None,
            lane_change: false,
            second_lead: None,
        },
    };
    let source = ClusterMessages {
        ccnc162: Some(template),
        ..Default::default()
    };
    let frames = canfd_cluster::messages(writer, cluster, &input, &source)?;
    let [sent] = frames.as_slice() else {
        return Err("expected a single cluster CAN frame".into());
    };
    assert_eq!((sent.address, sent.bus), (ADDRESS, input.bus.ecan));
    let values = signals(writer.packer.dbc.message("CCNC_0x162")?, &sent.data)?;
    Ok(Some(values))
}

#[derive(Default)]
struct Stats {
    frames: u64,
    side_frames: [u64; 4],
    slots: [u64; 5],
    codes: BTreeMap<u8, u64>,
}

impl Stats {
    fn add(&mut self, codes: [u8; 5]) {
        self.frames += 1;
        for (count, code) in self.slots.iter_mut().zip(codes) {
            *count += u64::from(code != 0);
            if code != 0 {
                *self.codes.entry(code).or_default() += 1;
            }
        }
        let sides = codes[1..].iter().filter(|&&code| code != 0).count();
        self.side_frames[sides.min(3)] += 1;
    }

    fn print(&self, label: &str) {
        println!(
            "{label} frames={} sides={:?} slots={:?} codes={:?}",
            self.frames, self.side_frames, self.slots, self.codes
        );
    }
}

enum Record {
    Input(Vec<u8>),
    Stock(Vec<u8>),
    Sent(Vec<u8>),
}

fn timeline(seg: u8, dir: &std::path::Path, size: usize) -> Result<Vec<(u64, Record)>> {
    let file = File::open(dir.join(format!("seg-{seg}.rlog.zst")))?;
    let mut input = std::io::BufReader::new(zstd::stream::read::Decoder::new(file)?);
    let mut records = Vec::new();
    let mut bytes = Vec::new();
    while framing::next(&mut input, &mut bytes)? {
        let msg = capnp::serialize::read_message_from_flat_slice(
            &mut bytes.as_slice(),
            Default::default(),
        )?;
        let event = msg.get_root::<event::Reader<'_>>()?;
        let now = event.get_log_mono_time();
        let Ok(which) = event.which() else { continue };
        let sent = matches!(which, event::Which::Sendcan(_));
        match which {
            event::Which::Can(frames) | event::Which::Sendcan(frames) => {
                for can in frames? {
                    if can.get_address() != ADDRESS || can.get_src() != if sent { 0 } else { 2 } {
                        continue;
                    }
                    let data = can.get_dat()?;
                    if data.len() == size {
                        let record = if sent {
                            Record::Sent(data.to_vec())
                        } else {
                            Record::Stock(data.to_vec())
                        };
                        records.push((now, record));
                    }
                }
            }
            event::Which::CarState(_)
            | event::Which::CarControl(_)
            | event::Which::RadarState(_)
            | event::Which::ModelV2(_)
            | event::Which::LivePose(_)
            | event::Which::LiveTracks(_)
            | event::Which::CustomReservedRawData2(_) => {
                records.push((now, Record::Input(bytes.clone())))
            }
            _ => {}
        }
    }
    // Logging interleaves queues. The latest dequeued message may be newer
    // than the recorded sendcan timestamp, so replay in monotonic-time order.
    records.sort_by_key(|(stamp, record)| (*stamp, matches!(record, Record::Sent(_))));
    Ok(records)
}

struct RouteReplay {
    writer: CanWriter,
    state: State,
    cluster: ClusterState,
    template: Option<Values>,
    frame: u32,
}

impl RouteReplay {
    fn new() -> Result<Self> {
        let dbc = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc");
        Ok(Self {
            writer: CanWriter::new(&dbc)?,
            state: State::new(&TOPICS, Options::default())?,
            cluster: ClusterState::default(),
            template: None,
            frame: 0,
        })
    }

    fn next(
        &mut self,
        now: u64,
        record: Record,
        message: &Message,
        fresh: &mut [u64; 3],
    ) -> Result<Option<(Values, Option<Values>)>> {
        let data = match record {
            Record::Input(input) => {
                self.state.update(now as f64 * 1e-9, &[input])?;
                return Ok(None);
            }
            Record::Stock(stock) => {
                self.template = Some(signals(message, &stock)?);
                return Ok(None);
            }
            Record::Sent(data) => data,
        };
        self.state.update(now as f64 * 1e-9, &[])?;
        let old = signals(message, &data)?;
        let new = self
            .template
            .as_ref()
            .map(|stock| {
                replay_next(
                    &self.state,
                    &mut self.cluster,
                    &mut self.writer,
                    stock,
                    now,
                    self.frame,
                    fresh,
                )
            })
            .transpose()?
            .flatten();
        if new.is_some() {
            self.frame += 5;
        }
        Ok(Some((old, new)))
    }
}

#[test]
#[ignore = "requires the local 00000487--ba09711cc7 rlog files"]
fn ccnc_route_replay() -> Result<()> {
    let dir =
        PathBuf::from(std::env::var_os("CCNC_REPLAY_LOG_DIR").ok_or("set CCNC_REPLAY_LOG_DIR")?);
    let mut replay = RouteReplay::new()?;
    let dbc = replay.writer.packer.dbc.clone();
    let message = dbc.message("CCNC_0x162")?;
    let mut total_before = Stats::default();
    let mut total_after = Stats::default();
    let trace = std::env::var_os("CCNC_REPLAY_TRACE").is_some();
    for seg in 4..=17 {
        let (mut before, mut after) = (Stats::default(), Stats::default());
        let mut cases = 0;
        let mut last_case = 0;
        let mut start = None;
        let mut missed = 0;
        let mut fresh = [0; 3];
        for (now, record) in timeline(seg, &dir, message.size)? {
            let start = *start.get_or_insert(now);
            let Some((recorded, replayed)) = replay.next(now, record, message, &mut fresh)? else {
                continue;
            };
            let old = slots(&recorded);
            before.add(old);
            total_before.add(old);
            if trace {
                println!(
                    "frame seg={seg} ns={now} old={:?} new={:?}",
                    positions(&recorded),
                    replayed.as_ref().map(positions)
                );
            }
            let Some(values) = replayed else {
                missed += 1;
                continue;
            };
            let new = slots(&values);
            assert!(new.iter().all(|code| matches!(code, 0 | 3 | 4)));
            after.add(new);
            total_after.add(new);
            let sides = |codes: [u8; 5]| codes[1..].iter().filter(|&&code| code != 0).count();
            if matches!(seg, 6 | 11 | 12 | 14)
                && cases < 3
                && sides(new) >= 2
                && sides(new) > sides(old)
                && now.saturating_sub(last_case) >= 1_000_000_000
            {
                let positions = positions(&values);
                println!(
                    "case seg={seg} t={:.2}s before={old:?} after={positions:?}",
                    now.saturating_sub(start) as f64 * 1e-9
                );
                cases += 1;
                last_case = now;
            }
        }
        assert!(
            fresh[0] > after.frames * 95 / 100,
            "seg {seg} has no reliable radar replay input"
        );
        before.print(&format!("seg {seg} before"));
        after.print(&format!(
            "seg {seg} after (missing input: {missed}, fresh tracks/model/pose: {fresh:?})"
        ));
        assert!(
            before.frames > 0 && after.frames > 0,
            "seg {seg} must include both streams"
        );
    }
    assert_eq!(
        total_before.side_frames[1], 8_176,
        "wrong baseline route window"
    );
    assert_eq!(
        total_before.side_frames[2], 228,
        "wrong baseline route window"
    );
    assert!(
        total_after.side_frames[2] + total_after.side_frames[3] > total_before.side_frames[2],
        "mode0 must restore additional multi-vehicle frames"
    );
    total_before.print("total before");
    total_after.print("total after");
    Ok(())
}

#[test]
#[ignore = "requires local rlog files; set CCNC_REPLAY_LOG_DIR and CCNC_REPLAY_SEGS=first-last"]
fn ccnc_left_yellow_replay() -> Result<()> {
    let dir =
        PathBuf::from(std::env::var_os("CCNC_REPLAY_LOG_DIR").ok_or("set CCNC_REPLAY_LOG_DIR")?);
    let range = std::env::var("CCNC_REPLAY_SEGS").map_err(|_| "set CCNC_REPLAY_SEGS=14-41")?;
    let (first, last) = range.split_once('-').ok_or("CCNC_REPLAY_SEGS=first-last")?;
    let (first, last): (u8, u8) = (first.parse()?, last.parse()?);
    let mut replay = RouteReplay::new()?;
    let dbc = replay.writer.packer.dbc.clone();
    let message = dbc.message("CCNC_0x162")?;
    let (mut frames, mut yellow, mut old_left, mut new_left) = (0u64, 0u64, 0u64, 0u64);
    for seg in first..=last {
        let mut fresh = [0; 3];
        for (now, record) in timeline(seg, &dir, message.size)? {
            let Some((recorded, replayed)) = replay.next(now, record, message, &mut fresh)? else {
                continue;
            };
            let Some(values) = replayed else { continue };
            frames += 1;
            let left_yellow = event_at(&replay.state, lane_marking::SERVICE, now)
                .map_or([None; 2], |event| lane_marking::read(event, now))[0]
                .is_some_and(|mark| mark.paint == Paint::Yellow);
            if !left_yellow {
                continue;
            }
            yellow += 1;
            let shown = |values: &Values| [1, 3].map(|i| values[SLOT_FIELDS[i][2]] != 0.);
            let (old, new) = (shown(&recorded), shown(&values));
            old_left += u64::from(old.iter().any(|v| *v));
            new_left += u64::from(new.iter().any(|v| *v));
            if new.iter().any(|v| *v) && std::env::var_os("CCNC_REPLAY_TRACE").is_some() {
                println!(
                    "yellow seg={seg} ns={now} old={:?} new={:?}",
                    positions(&recorded),
                    positions(&values)
                );
            }
        }
    }
    println!(
        "left yellow frames: replayed={frames} yellow={yellow} recorded_left_slots={old_left} replayed_left_slots={new_left}"
    );
    Ok(())
}
#[test]
#[ignore = "requires the local 00000496--3b77d7a29c rlog files"]
fn ccnc_close_front_replay() -> Result<()> {
    let dir =
        PathBuf::from(std::env::var_os("CCNC_REPLAY_LOG_DIR").ok_or("set CCNC_REPLAY_LOG_DIR")?);
    let mut replay = RouteReplay::new()?;
    let dbc = replay.writer.packer.dbc.clone();
    let message = dbc.message("CCNC_0x162")?;
    let (mut recorded, mut replayed) = (Stats::default(), Stats::default());
    let (mut recorded_close, mut replayed_close) = ([0; 2], [0; 2]);
    let trace = std::env::var_os("CCNC_REPLAY_TRACE").is_some();
    let count_short = |counts: &mut [u64; 2], values: &Values, lead_distance: f64| {
        if values["FF_DETECT"] == 0. {
            return;
        }
        let distance = values["FF_DISTANCE"];
        counts[0] += u64::from(0. < distance && distance < 10.);
        // Mode0 draws 80% of the range. Allow 2 m for filter lag and CAN quantization.
        counts[1] +=
            u64::from((10. ..=20.).contains(&distance) && 0.8 * lead_distance - distance > 2.);
    };
    for seg in 83..=85 {
        let frames_before_seg = replayed.frames;
        let mut fresh = [0; 3];
        for (now, record) in timeline(seg, &dir, message.size)? {
            let Some((old, new)) = replay.next(now, record, message, &mut fresh)? else {
                continue;
            };
            recorded.add(slots(&old));
            let lead = match event_at(&replay.state, "radarState", now).map(|e| e.which()) {
                Some(Ok(event::Which::RadarState(radar))) => Some(radar?.get_lead_one()?),
                _ => None,
            };
            let lead = lead.filter(|lead| lead.get_status());
            if trace {
                let lead = lead.map(|lead| (lead.get_radar_track_id(), lead.get_d_rel()));
                println!(
                    "frame seg={seg} ns={now} lead={lead:?} old={:?} new={:?}",
                    positions(&old),
                    new.as_ref().map(positions)
                );
            }
            if let Some(new) = &new {
                replayed.add(slots(new));
            }
            if let Some(lead) =
                lead.filter(|lead| lead.get_radar_track_id() == 35 && lead.get_d_rel() >= 20.)
            {
                let d_rel = f64::from(lead.get_d_rel());
                count_short(&mut recorded_close, &old, d_rel);
                if let Some(new) = &new {
                    count_short(&mut replayed_close, new, d_rel);
                }
            }
        }
        assert!(fresh[0] > (replayed.frames - frames_before_seg) * 95 / 100);
    }
    recorded.print("recorded");
    replayed.print("replayed");
    println!(
        "short FF with distant track 35 (<10 m, 10–20 m): recorded={recorded_close:?} replayed={replayed_close:?}"
    );
    assert_eq!(recorded_close, [52, 134], "wrong incident route window");
    assert!(replayed.frames >= recorded.frames * 99 / 100);
    assert_eq!(replayed.slots[0], replayed.frames);
    assert_eq!(replayed_close, [0, 0]);
    assert_eq!(
        replayed.slots[1..],
        [0, 2964, 0, 2516],
        "side-slot occupancy differs from the unpatched replay"
    );
    Ok(())
}

fn stopped_front_inputs(
    record: &mut Record,
    model_speed: Option<f32>,
    drop_radar_leads: bool,
) -> Result<()> {
    let Record::Input(bytes) = record else {
        return Ok(());
    };
    let source =
        capnp::serialize::read_message_from_flat_slice(&mut bytes.as_slice(), Default::default())?;
    let root = source.get_root::<event::Reader<'_>>()?;
    let mut adjusted = capnp::message::Builder::new_default();
    match (root.which()?, model_speed) {
        (event::Which::ModelV2(_), Some(model_speed)) => {
            adjusted.set_root(root)?;
            let event::Which::ModelV2(model) =
                adjusted.get_root::<event::Builder<'_>>()?.which()?
            else {
                unreachable!();
            };
            let mut leads = model?.get_leads_v3()?;
            for index in 0..leads.len() {
                let mut speed = leads.reborrow().get(index).get_v()?;
                if !speed.is_empty() {
                    speed.set(0, model_speed);
                }
            }
        }
        (event::Which::RadarState(_), _) if drop_radar_leads => {
            adjusted.set_root(root)?;
            let event::Which::RadarState(radar) =
                adjusted.get_root::<event::Builder<'_>>()?.which()?
            else {
                unreachable!();
            };
            let mut radar = radar?;
            radar.reborrow().get_lead_one()?.set_status(false);
            radar.get_lead_two()?.set_status(false);
        }
        _ => return Ok(()),
    }
    *bytes = capnp::serialize::write_message_to_words(&adjusted);
    Ok(())
}

#[test]
#[ignore = "requires the local 00000496--3b77d7a29c segment 30 rlog"]
fn ccnc_stopped_front_replay() -> Result<()> {
    let dir =
        PathBuf::from(std::env::var_os("CCNC_REPLAY_LOG_DIR").ok_or("set CCNC_REPLAY_LOG_DIR")?);
    // Start with a fresh local display before scoring the same stopped car (track 32).
    const START: u64 = 1_860_150_000_000;
    const FIRST_SCORED: u64 = 1_860_400_000_000;
    const END: u64 = 1_861_620_000_000;

    let trace = std::env::var_os("CCNC_REPLAY_TRACE").is_some();
    let mut failures = Vec::new();
    let mut baseline = Vec::new();
    for (model_speed, drop_radar_leads) in [
        (None, false),
        (None, true),
        (Some(5.01), false),
        (Some(5.8), false),
        (Some(5.01), true),
        (Some(5.8), true),
    ] {
        let mut replay = RouteReplay::new()?;
        let dbc = replay.writer.packer.dbc.clone();
        let message = dbc.message("CCNC_0x162")?;
        let mut fresh = [0; 3];
        let mut samples = Vec::new();
        let original = model_speed.is_none() && !drop_radar_leads;
        let mut mismatch_count = 0;
        let mut first_mismatch = None;
        for (now, mut record) in timeline(30, &dir, message.size)? {
            if !(START..=END).contains(&now) {
                continue;
            }
            stopped_front_inputs(&mut record, model_speed, drop_radar_leads)?;
            let fresh_before = fresh;
            let Some((_, Some(values))) = replay.next(now, record, message, &mut fresh)? else {
                continue;
            };
            if now < FIRST_SCORED {
                continue;
            }
            assert!(fresh[0] > fresh_before[0] && fresh[1] > fresh_before[1]);
            let Some(Ok(event::Which::RadarState(radar))) =
                event_at(&replay.state, "radarState", now).map(|event| event.which())
            else {
                return Err("missing radarState during the stopped approach".into());
            };
            let radar = radar?;
            let logged_lead = radar.get_lead_one()?;
            let distance = f64::from(logged_lead.get_d_rel());
            assert_eq!(logged_lead.get_radar_track_id(), 32);
            assert!(logged_lead.get_radar());
            assert!((5.8..=8.1).contains(&distance));
            assert_eq!(logged_lead.get_status(), !drop_radar_leads);
            assert!(!radar.get_lead_two()?.get_status());
            let Some(Ok(event::Which::CarState(car))) =
                event_at(&replay.state, "carState", now).map(|event| event.which())
            else {
                return Err("missing carState during the stopped approach".into());
            };
            assert!((car?.get_v_ego() + logged_lead.get_v_rel()).abs() < 0.8);

            let ff = positions(&values)[0];
            if trace {
                println!("stopped ns={now} speed={model_speed:?} drop_radar_leads={drop_radar_leads} ff={ff:?}");
            }
            let matches = if original {
                baseline.push((now, ff));
                ff.0 == 4 && (ff.1 - 0.8 * distance).abs() < 0.4
            } else {
                baseline.get(samples.len()) == Some(&(now, ff))
            };
            if !matches {
                mismatch_count += 1;
                first_mismatch.get_or_insert((now, distance, ff));
            }
            samples.push((distance, ff));
        }
        assert_eq!(samples.len(), 24, "wrong stopped approach window");
        println!(
            "model speed={model_speed:?} drop_radar_leads={drop_radar_leads} frames={} first={:?} last={:?}",
            samples.len(),
            samples.first(),
            samples.last(),
        );
        if let Some(first_mismatch) = first_mismatch {
            failures.push((
                model_speed,
                drop_radar_leads,
                mismatch_count,
                first_mismatch,
            ));
        }
    }
    assert!(
        failures.is_empty(),
        "unexpected FF wire output: {failures:?}"
    );
    Ok(())
}
