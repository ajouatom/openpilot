use crate::Error;
use openpilot_cereal::{
    car_capnp::{car_control, car_state},
    custom_capnp::{carrot_man, carrot_navi_state},
    log_capnp::{
        device_state, driver_monitoring_state, event, frame_data, init_data, live_calibration_data,
        live_delay_data, radar_state,
    },
};
use openpilot_messaging::state::State;
use openpilot_modeld::calibration::{CalibrationUpdate, DrivingCalibration};

pub const TOPICS: &[&str] = &[
    "deviceState",
    "carState",
    "roadCameraState",
    "liveCalibration",
    "driverMonitoringState",
    "carControl",
    "selfdriveState",
    "liveDelay",
    "carrotMan",
    "radarState",
    "livePose",
    "carrotNavi",
    "customReservedRawData2",
    // xiaogeVision (Carrot recognizer): the stop line for the turn desire.
    "customReservedRawData0",
];
pub const OUTPUTS: &[&str] = &[
    "modelV2",
    "drivingModelData",
    "cameraOdometry",
    // NOO input v0 (`crate::noo`), 5 Hz while navigation or the recognizer is alive.
    "nooInput",
    // NOO auxiliary head (`crate::noo_aux`), every frame of a model with `noo_aux`.
    "nooAux",
];

pub struct Inputs<'a> {
    pub device: device_state::Reader<'a>,
    pub car: car_state::Reader<'a>,
    pub road: frame_data::Reader<'a>,
    pub calibration: live_calibration_data::Reader<'a>,
    pub monitoring: driver_monitoring_state::Reader<'a>,
    pub control: car_control::Reader<'a>,
    pub delay: live_delay_data::Reader<'a>,
    pub navigation: carrot_man::Reader<'a>,
    pub radar: radar_state::Reader<'a>,
}

macro_rules! topic {
    ($state:expr, $name:literal, $kind:ident) => {{
        let event::$kind(value) = $state.topic($name)?.event()?.which()? else {
            return Err(Error::Contract(concat!("expected ", $name)));
        };
        value?
    }};
}

impl<'a> Inputs<'a> {
    pub fn read(state: &'a State) -> Result<Self, Error> {
        Ok(Self {
            device: topic!(state, "deviceState", DeviceState),
            car: topic!(state, "carState", CarState),
            road: topic!(state, "roadCameraState", RoadCameraState),
            calibration: topic!(state, "liveCalibration", LiveCalibration),
            monitoring: topic!(state, "driverMonitoringState", DriverMonitoringState),
            control: topic!(state, "carControl", CarControl),
            delay: topic!(state, "liveDelay", LiveDelay),
            navigation: topic!(state, "carrotMan", CarrotMan),
            radar: topic!(state, "radarState", RadarState),
        })
    }

    pub fn update_calibration(
        &self,
        state: &State,
        target: &mut DrivingCalibration,
        yaw_trim: f64,
        main_wide: bool,
        use_extra: bool,
    ) -> Result<(), Error> {
        if !state.topic("liveCalibration")?.updated
            || !state.topic("roadCameraState")?.seen
            || !state.topic("deviceState")?.seen
        {
            return Ok(());
        }
        let rpy = self.calibration.get_rpy_calib()?;
        if rpy.len() != 3 {
            return Err(Error::Contract(
                "driving calibration must have three angles",
            ));
        }
        let device = match self.device.get_device_type()? {
            init_data::DeviceType::Unknown => "unknown",
            init_data::DeviceType::Neo => "neo",
            init_data::DeviceType::ChffrAndroid => "chffrAndroid",
            init_data::DeviceType::ChffrIos => "chffrIos",
            init_data::DeviceType::Tici => "tici",
            init_data::DeviceType::Pc => "pc",
            init_data::DeviceType::Tizi => "tizi",
            init_data::DeviceType::Mici => "mici",
        };
        let sensor = match self.road.get_sensor()? {
            frame_data::ImageSensor::Unknown => "unknown",
            frame_data::ImageSensor::Ar0231 => "ar0231",
            frame_data::ImageSensor::Ox03c10 => "ox03c10",
            frame_data::ImageSensor::Os04c10 => "os04c10",
        };
        target.update(CalibrationUpdate {
            updated: true,
            road_seen: true,
            device_seen: true,
            rpy: [rpy.get(0), rpy.get(1), rpy.get(2)],
            calibrated: self.calibration.get_cal_status()?
                == live_calibration_data::Status::Calibrated,
            yaw_trim_degrees: yaw_trim,
            device,
            sensor,
            main_wide,
            use_extra,
        })?;
        Ok(())
    }
}

/// The road camera's height above the road (openpilot's model assumption).
const CAMERA_HEIGHT_M: f64 = 1.22;
/// A stop line older than this (recognition to now) is not used.
const STOP_LINE_MAX_AGE_S: f64 = 0.4;
/// Beyond this the row-to-distance error grows past a lane's length.
const STOP_LINE_MAX_M: f64 = 60.0;

/// `[roll, pitch, yaw]` to the device-from-calibration rotation (as
/// calibrationd's `orientation::rotation`).
fn rotation([roll, pitch, yaw]: [f64; 3]) -> [[f64; 3]; 3] {
    let (sx, cx) = roll.sin_cos();
    let (sy, cy) = pitch.sin_cos();
    let (sz, cz) = yaw.sin_cos();
    [
        [cz * cy, cz * sy * sx - sz * cx, cz * sy * cx + sz * sx],
        [sz * cy, sz * sy * sx + cz * cx, sz * sy * cx - cz * sx],
        [-sy, cy * sx, cy * cx],
    ]
}

/// Metres ahead of the camera of a road point seen on full-frame `row`, from
/// the calibrated camera pose (same projection as the lead-brake observer:
/// forward = R0.p, down = R2.p, row = cy + f down/forward, p = [d, 0, h]).
pub fn ground_distance(row: f64, width: u32, height: u32, rpy: [f64; 3]) -> Option<f64> {
    if !(0. ..f64::from(height)).contains(&row) {
        return None;
    }
    let focal = match width {
        1928 => 2648.0,
        1344 => 1141.5,
        _ => return None,
    };
    let k = (row - f64::from(height) / 2.0) / focal;
    let r = rotation(rpy);
    let denominator = k * r[0][0] - r[2][0];
    if denominator <= 1e-6 {
        return None; // at or above the horizon
    }
    let distance = CAMERA_HEIGHT_M * (r[2][2] - k * r[0][2]) / denominator;
    (distance.is_finite() && distance > 0.0 && distance <= STOP_LINE_MAX_M).then_some(distance)
}

// This path runs every model frame. Skip the unrelated lane, BSD and obstacle data.
#[derive(serde::Deserialize)]
struct Vision {
    recog: StopLine,
}

#[derive(serde::Deserialize)]
#[serde(rename_all = "camelCase")]
struct StopLine {
    valid: Option<bool>,
    stop_line: bool,
    stop_line_row: f64,
    frame_width: u32,
    frame_height: u32,
    received_mono_time_nanos: u64,
}

/// The recognizer's stop line ahead in metres, moved on by the distance driven
/// since that frame; `None` without a fresh one.
pub fn stop_line(state: &State, rpy: Option<[f64; 3]>, v_ego: f64, now: f64) -> Option<f64> {
    let rpy = rpy?;
    let topic = state.topic("customReservedRawData0").ok()?;
    if !topic.fresh(now, STOP_LINE_MAX_AGE_S) || !v_ego.is_finite() {
        return None;
    }
    let event::CustomReservedRawData0(bytes) = topic.event().ok()?.which().ok()? else {
        return None;
    };
    let Vision { recog } = serde_json::from_slice(bytes.ok()?).ok()?;
    if !recog.stop_line || recog.valid == Some(false) || recog.received_mono_time_nanos == 0 {
        return None;
    }
    let age = item_age(
        recog.received_mono_time_nanos,
        topic.log_mono_time,
        now - topic.receive_time,
    )?;
    if age > STOP_LINE_MAX_AGE_S {
        return None;
    }
    let distance = ground_distance(
        recog.stop_line_row,
        recog.frame_width,
        recog.frame_height,
        rpy,
    )?;
    Some((distance - v_ego.max(0.0) * age).max(0.0))
}

pub(crate) fn navi_on_route(navi: carrot_navi_state::Reader<'_>) -> Result<bool, Error> {
    Ok(navi.get_schema_version() == 1
        && navi.get_connected()
        && navi
            .get_session_id()?
            .to_str()
            .is_ok_and(|id| !id.is_empty())
        && !navi.get_navigation_status()?.get_off_route())
}

/// An enclosing message can be new while individual items are old.
pub(crate) fn item_age(received: u64, published: u64, since_publish: f64) -> Option<f64> {
    if !since_publish.is_finite() || since_publish < 0. {
        return None;
    }
    // Older senders omit per-item timestamps.
    if received == 0 {
        return Some(since_publish);
    }
    Some(published.checked_sub(received)? as f64 * 1e-9 + since_publish)
}

fn lane_recent(received: u64, published: u64, since_publish: f64) -> bool {
    item_age(received, published, since_publish).is_some_and(|age| age <= 3.)
}

/// TMAP lane guidance (carrotNavi.laneCurrent) for the desire helper.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct NavLane {
    pub count: i64,
    pub current: i64,
    pub on_route: Vec<i64>,
    pub distance: f64,
}

/// The lane guidance while carrotNavi is alive and valid and the guidance is
/// present and visible; `None` without a navigation app.
pub fn nav_lane(state: &State) -> Result<Option<NavLane>, Error> {
    let topic = state.topic("carrotNavi")?;
    if !(topic.seen && topic.alive && topic.valid) {
        return Ok(None);
    }
    let event::CarrotNavi(value) = topic.event()?.which()? else {
        return Ok(None);
    };
    let navi = value?;
    if !navi_on_route(navi)? {
        return Ok(None);
    }
    current_lane(
        navi,
        topic.log_mono_time,
        crate::clock::monotonic() - topic.receive_time,
    )
}

/// Keep the model and the desire helper on the same visible lane guidance.
pub(crate) fn current_lane(
    navi: carrot_navi_state::Reader<'_>,
    published: u64,
    age: f64,
) -> Result<Option<NavLane>, Error> {
    let lane = navi.get_lane_current()?;
    let meta = lane.get_meta()?;
    if !meta.get_present()
        || !lane.get_visible()
        || lane.get_distance_m() < 0
        || !lane_recent(meta.get_received_mono_time_nanos(), published, age)
    {
        return Ok(None);
    }
    let count = i64::from(lane.get_count());
    let current = i64::from(lane.get_current_lane());
    if !(1..=count).contains(&current) {
        return Ok(None);
    }
    let available = lane.get_available()?;
    Ok(Some(NavLane {
        count,
        current,
        on_route: (0..available.len())
            .take_while(|&i| i64::from(i) < count)
            .filter(|&i| available.get(i) != 0)
            .map(|i| i64::from(i) + 1)
            .collect(),
        distance: f64::from(lane.get_distance_m()),
    }))
}

const CCNC_LANE_MAX_AGE_NS: u64 = 500_000_000;

/// Fresh Jetlink CCNC yellow boundary block (`[left, right]`) for
/// automatic lane-change gating only. Never used for steering or longitudinal.
pub fn ccnc_alc_block(
    state: &State,
    now_ns: u64,
) -> Result<[openpilot_desire::types::RemoteLaneBlock; 2], Error> {
    use openpilot_desire::types::RemoteLaneBlock;
    let topic = state.topic("customReservedRawData2")?;
    if !(topic.seen && topic.valid) {
        return Ok([RemoteLaneBlock::None; 2]);
    }
    let ev = topic.event()?;
    if !ev.get_valid() {
        return Ok([RemoteLaneBlock::None; 2]);
    }
    let Some(age) = now_ns
        .checked_sub(ev.get_log_mono_time())
        .filter(|age| *age <= CCNC_LANE_MAX_AGE_NS)
    else {
        return Ok([RemoteLaneBlock::None; 2]);
    };
    let event::CustomReservedRawData2(bytes) = ev.which()? else {
        return Ok([RemoteLaneBlock::None; 2]);
    };
    let bytes = bytes?;
    if bytes.len() > 8192 {
        return Ok([RemoteLaneBlock::None; 2]);
    }
    let Ok(packet) = serde_json::from_slice::<serde_json::Value>(bytes) else {
        return Ok([RemoteLaneBlock::None; 2]);
    };
    if packet["type"] != "ccncLaneMarking" || packet["version"] != 1 {
        return Ok([RemoteLaneBlock::None; 2]);
    }
    let alc = &packet["alcBlock"];
    if !alc.is_object() {
        return Ok([RemoteLaneBlock::None; 2]);
    }
    Ok(["left", "right"].map(|side| {
        let age_key = if side == "left" {
            "leftAgeNs"
        } else {
            "rightAgeNs"
        };
        let Some(color_age) = alc[age_key].as_u64() else {
            return RemoteLaneBlock::None;
        };
        if color_age > CCNC_LANE_MAX_AGE_NS - age {
            return RemoteLaneBlock::None;
        }
        match alc[side].as_str() {
            Some("yellow") => RemoteLaneBlock::Yellow,
            _ => RemoteLaneBlock::None,
        }
    }))
}

#[cfg(test)]
mod stop_line_tests {
    use super::ground_distance;

    #[test]
    fn lane_receipt_cannot_be_in_the_future_or_refreshed_by_the_envelope() {
        use super::lane_recent;

        let sent = 5_000_000_000;
        assert!(lane_recent(sent - 2_500_000_000, sent, 0.5));
        assert!(!lane_recent(sent - 2_500_000_000, sent, 0.51));
        assert!(!lane_recent(sent + 1, sent, 0.));
        assert!(!lane_recent(sent, sent, -0.1));
        assert!(lane_recent(0, sent, 0.5));
        assert!(!lane_recent(0, sent, 3.1));
    }

    #[test]
    fn a_road_row_becomes_metres_ahead() {
        // level camera, 1928x1208 (f 2648, cy 604): 20 m is 161.5 rows down
        let row = 604.0 + 2648.0 * 1.22 / 20.0;
        let d = ground_distance(row, 1928, 1208, [0.0; 3]).unwrap();
        assert!((d - 20.0).abs() < 1e-6, "{d}");
        // 1344x760 (f 1141.5, cy 380)
        let row = 380.0 + 1141.5 * 1.22 / 10.0;
        assert!((ground_distance(row, 1344, 760, [0.0; 3]).unwrap() - 10.0).abs() < 1e-6);
        // the calibrated pitch moves the horizon: the same row is another distance
        let row = 604.0 + 2648.0 * 1.22 / 20.0;
        let pitched = ground_distance(row, 1928, 1208, [0.0, 0.02, 0.0]).unwrap();
        assert!((pitched - 20.0).abs() > 2.0, "{pitched}");
        // at or above the horizon, or an unknown camera: none
        assert!(ground_distance(604.0, 1928, 1208, [0.0; 3]).is_none());
        assert!(ground_distance(900.0, 1920, 1080, [0.0; 3]).is_none());
        assert!(ground_distance(1208., 1928, 1208, [0.; 3]).is_none());
        assert!(ground_distance(f64::NAN, 1928, 1208, [0.; 3]).is_none());
    }
}

#[cfg(test)]
mod ccnc_tests {
    use super::*;
    use openpilot_desire::types::RemoteLaneBlock::{None as Clear, Yellow};
    use openpilot_messaging::state::Options;

    #[test]
    fn only_fresh_control_evidence_can_block_a_lane_change() {
        let mut state = State::new(TOPICS, Options::default()).unwrap();
        let sent = 1_000_000_000;
        assert_eq!(ccnc_alc_block(&state, sent).unwrap(), [Clear; 2]);
        let publish = |state: &mut State, valid, payload: &[u8]| {
            let mut msg = capnp::message::Builder::new_default();
            let mut ev = msg.init_root::<event::Builder>();
            ev.set_valid(valid);
            ev.set_log_mono_time(sent);
            ev.set_custom_reserved_raw_data2(payload);
            state
                .update(1., &[capnp::serialize::write_message_to_words(&msg)])
                .unwrap();
        };
        let bytes = br#"{"type":"ccncLaneMarking","version":1,"right":{"color":"yellow"},
          "alcBlock":{"left":"yellow","leftAgeNs":100000000,"right":"blue","rightAgeNs":0}}"#;
        publish(&mut state, true, bytes);
        assert_eq!(
            ccnc_alc_block(&state, sent + 400_000_000).unwrap(),
            [Yellow, Clear]
        );
        for now in [sent - 1, sent + 400_000_001, sent + 500_000_001] {
            assert_eq!(ccnc_alc_block(&state, now).unwrap(), [Clear; 2]);
        }
        for (valid, payload) in [(false, bytes.as_slice()), (true, b"{"), (true, &[0; 8193])] {
            publish(&mut state, valid, payload);
            assert_eq!(ccnc_alc_block(&state, sent).unwrap(), [Clear; 2]);
        }
    }
}
