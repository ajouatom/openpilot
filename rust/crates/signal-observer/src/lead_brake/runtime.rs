use super::{Admission, Budget, Context, Detector};
use crate::{
    pixels::Rgb,
    runtime::{monotonic_ns, Error},
    transport,
};
use openpilot_calibrationd::orientation::rotation;
use openpilot_cereal::car_capnp::car_state;
use openpilot_cereal::log_capnp::{event, live_calibration_data};
use openpilot_messaging::{parked, runtime::SubMaster, state::Options};
use openpilot_params::Params;
use openpilot_plannerd::signal::start::departed_signal_stop;
use serde_json::{json, Value};
use std::{path::Path, time::Duration};
pub const PATH: &str = "/dev/shm/carrot_lead_brake_lights.json";
const TOPICS: [&str; 4] = ["radarState", "modelV2", "carState", "liveCalibration"];
const ROAD: [&str; 5] = [
    "carState",
    "longitudinalPlan",
    "liveCalibration",
    "radarState",
    "selfdriveState",
];
const SHARED: [&str; 6] = [TOPICS[0], TOPICS[1], TOPICS[2], TOPICS[3], ROAD[1], ROAD[4]];
/// A car this close is the first one's, not ours (`lead` of the start guard).
const NEAR_LEAD: f32 = 15.;

#[derive(Clone, Copy)]
struct RoadSample {
    valid: bool,
    stamp: f64,
    flag: bool,
}
impl RoadSample {
    fn asserted(self, now: f64, max_age: f64) -> bool {
        self.valid && self.flag && self.stamp > 0. && (0.0..=max_age).contains(&(now - self.stamp))
    }
}

fn mainline_at(now: f64, car: Option<RoadSample>, plan: Option<RoadSample>) -> bool {
    // On a JC the planner can report suspension while probing for signals.
    car.is_some_and(|x| x.asserted(now, 0.10)) && plan.is_some_and(|x| x.asserted(now, 0.25))
}

/// The road's down vector in camera axes, from a finished calibration only.
fn road_down(calibrated: bool, rpy: &[f64]) -> Option<[f64; 3]> {
    let [roll, pitch, yaw] = *rpy else {
        return None;
    };
    let r = rotation([roll, pitch, yaw]);
    let down = [r[0][2], r[1][2], r[2][2]];
    (calibrated && down.iter().all(|v| v.is_finite())).then_some(down)
}

fn still_first(stood: bool, speed: f64) -> bool {
    speed.abs() <= 0.3 || stood && speed.is_finite() && !departed_signal_stop(speed)
}

fn standing(can: bool, drive: bool, still_without_gas: bool, speed: f64) -> bool {
    can && drive && still_without_gas && speed.abs() < 0.1
}

fn on_mainline(state: &openpilot_messaging::state::State, current: f64) -> Result<bool, Error> {
    let car = state.topic("carState")?;
    let plan = state.topic("longitudinalPlan")?;
    if !car.seen || !plan.seen {
        return Ok(false);
    }
    let event::CarState(cs) = car.event()?.which()? else {
        return Ok(false);
    };
    let event::LongitudinalPlan(lp) = plan.event()?.which()? else {
        return Ok(false);
    };
    let cs = cs?;
    Ok(mainline_at(
        current,
        Some(RoadSample {
            valid: car.fresh(current, 0.10) && cs.get_can_valid() && !cs.get_can_timeout(),
            stamp: car.log_mono_time as f64 * 1e-9,
            flag: cs.get_navi_motorway(),
        }),
        Some(RoadSample {
            valid: plan.fresh(current, 0.25),
            stamp: plan.log_mono_time as f64 * 1e-9,
            flag: lp?.get_signal_detection_suspended(),
        }),
    ))
}

/// Why no signal is read now. In Park the foot on the brake ends the rest: the gear moves
/// next (204 of 221 times it was down 0.3 s before), and a lamp needs three pictures.
fn rest(parked: bool, brake: bool, mainline: bool) -> Option<&'static str> {
    if parked && !brake {
        Some("Park")
    } else {
        mainline.then_some("Mainline")
    }
}

#[derive(Default)]
pub struct Runtime {
    output: Option<std::path::PathBuf>,
    params: Option<Params>,
    enabled: bool,
    next_parameter: f64,
    budget: Budget,
    subscriber: Option<SubMaster>,
    road: bool,
    detector: Detector,
    session: String,
    stood: bool,
    next_log: f64,
    next_error: f64,
}
fn now() -> f64 {
    monotonic_ns() as f64 / 1e9
}
pub struct Frame<'a, T = &'a Rgb> {
    pub mode_enabled: bool,
    pub rgb: T,
    pub frame_id: u32,
    pub stamp: f64,
    pub session: &'a str,
    pub work_start: f64,
}
impl Runtime {
    fn refresh_enabled(&mut self, mode_enabled: bool, current: f64) {
        if mode_enabled && current >= self.next_parameter {
            self.enabled = (|| -> Result<bool, Error> {
                if self.params.is_none() {
                    self.params = Some(Params::for_runtime()?);
                }
                Ok(self
                    .params
                    .as_ref()
                    .ok_or("brake Params absent")?
                    .get_bool("LeadBrakeLights")?)
            })()
            .unwrap_or(false);
            self.next_parameter = current + 0.5;
        }
    }

    // Classical C4 only. The road subscription survives LeadBrakeLights=0.
    pub fn rest(&mut self) -> Option<&'static str> {
        let before = self.enabled;
        self.refresh_enabled(true, now());
        if !self.road || before != self.enabled {
            self.subscriber = None;
            self.road = true;
        }
        let topics: &[&str] = if self.enabled { &SHARED } else { &ROAD };
        let result = (|| -> Result<Option<&'static str>, Error> {
            if self.subscriber.is_none() {
                self.subscriber = Some(SubMaster::for_runtime(topics, Options::default())?);
            }
            let sub = self.subscriber.as_mut().ok_or("road subscriber absent")?;
            sub.update(Duration::ZERO)?;
            let state = &sub.state;
            let brake = match state.topic("carState")?.event()?.which()? {
                event::CarState(car) => car?.get_brake_pressed(),
                _ => false,
            };
            Ok(rest(parked(state), brake, on_mainline(state, now())?))
        })();
        result.unwrap_or(None)
    }

    /// Standing in D on a fresh carState. Read after rest().
    pub fn stopped_in_drive(&self) -> bool {
        (|| -> Result<bool, Error> {
            let sub = self.subscriber.as_ref().ok_or("road subscriber absent")?;
            let topic = sub.state.topic("carState")?;
            if !topic.fresh(now(), 0.13) {
                return Ok(false);
            }
            let event::CarState(car) = topic.event()?.which()? else {
                return Ok(false);
            };
            let car = car?;
            Ok(standing(
                car.get_can_valid() && !car.get_can_timeout(),
                car.get_gear_shifter()? == car_state::GearShifter::Drive,
                car.get_standstill() && !car.get_gas_pressed(),
                f64::from(car.get_v_ego()),
            ))
        })()
        .unwrap_or(false)
    }

    /// The car has stood and not left yet, with no car close ahead. Read after rest().
    pub fn first_in_line(&mut self) -> bool {
        let speed = (|| -> Result<Option<f32>, Error> {
            let state = &self
                .subscriber
                .as_ref()
                .ok_or("road subscriber absent")?
                .state;
            let (car, radar) = (state.topic("carState")?, state.topic("radarState")?);
            let current = now();
            if !car.fresh(current, 0.25) || !radar.fresh(current, 0.25) {
                return Ok(None);
            }
            let event::RadarState(radar) = radar.event()?.which()? else {
                return Ok(None);
            };
            let lead = radar?.get_lead_one()?;
            let event::CarState(car) = car.event()?.which()? else {
                return Ok(None);
            };
            let near = lead.get_status() && lead.get_d_rel() < NEAR_LEAD;
            let car = car?;
            let drive = car.get_gear_shifter()? == car_state::GearShifter::Drive;
            Ok((drive && !near).then_some(car.get_v_ego()))
        })()
        .unwrap_or(None);
        self.stood = speed.is_some_and(|v| still_first(self.stood, f64::from(v)));
        self.stood
    }

    /// The horizon to judge lamps by, read after rest(), which refreshes
    /// the subscription every frame. None judges every lamp, as before:
    /// - while calibrating, or without a fresh valid liveCalibration/carState;
    /// - over 5 km/h, where the start guard no longer holds a stop. Down a
    ///   grade a real signal far ahead hangs under the calibrated horizon: on
    ///   the 12-17 drive (route 52, segment 9) two stayed red under 0.5 deg for
    ///   3 s at 42 km/h. In 21 h of logs the lowest at 5 km/h or less was 0.81.
    /// `wide`: in the axes of the wide camera.
    pub fn horizon(&self, wide: bool) -> Option<[f64; 3]> {
        let state = &self.subscriber.as_ref()?.state;
        let current = now();
        let car = state.topic("carState").ok()?;
        let calibration = state.topic("liveCalibration").ok()?;
        if !car.fresh(current, 0.25) || !calibration.fresh(current, 2.) {
            return None;
        }
        let event::CarState(value) = car.event().ok()?.which().ok()? else {
            return None;
        };
        let speed = f64::from(value.ok()?.get_v_ego());
        if !speed.is_finite() || departed_signal_stop(speed) {
            return None;
        }
        match calibration.event().ok()?.which().ok()? {
            event::LiveCalibration(value) => {
                let c = value.ok()?;
                let rpy: Vec<f64> = c.get_rpy_calib().ok()?.iter().map(f64::from).collect();
                let down = road_down(
                    c.get_cal_status().ok()? == live_calibration_data::Status::Calibrated,
                    &rpy,
                )?;
                if !wide {
                    return Some(down);
                }
                let euler = c.get_wide_from_device_euler().ok()?;
                let r = (euler.len() == 3)
                    .then(|| rotation([0, 1, 2].map(|i| f64::from(euler.get(i)))))?;
                let down = r.map(|row| row[0] * down[0] + row[1] * down[1] + row[2] * down[2]);
                down.iter().all(|v| v.is_finite()).then_some(down)
            }
            _ => None,
        }
    }

    pub fn update(
        &mut self,
        frame: Frame<'_>,
        event: &mut impl FnMut(&str, Value) -> Result<(), Error>,
    ) {
        self.observe(
            frame,
            |detector, rgb, stamp, c| detector.process(rgb, stamp, c),
            event,
        );
    }
    pub fn update_crop<F>(
        &mut self,
        frame: Frame<'_, F>,
        event: &mut impl FnMut(&str, Value) -> Result<(), Error>,
    ) where
        F: FnOnce([i32; 4]) -> Result<Rgb, Error>,
    {
        self.observe(
            frame,
            |detector, crop, stamp, c| detector.process_with_crop(stamp, c, (1344, 760), crop),
            event,
        );
    }
    fn observe<T>(
        &mut self,
        frame: Frame<'_, T>,
        inspect: impl FnOnce(&mut Detector, T, f64, &Context) -> Result<Value, Error>,
        event: &mut impl FnMut(&str, Value) -> Result<(), Error>,
    ) {
        if let Err(error) = self.update_inner(frame, inspect, event) {
            let now = now();
            self.detector.reset();
            self.budget.overrun(now);
            if now >= self.next_error {
                let _ = event("leadBrakeLightsFailed", json!({"error":error.to_string()}));
                self.next_error = now + 1.;
            }
        }
    }
    fn update_inner<T>(
        &mut self,
        frame: Frame<'_, T>,
        inspect: impl FnOnce(&mut Detector, T, f64, &Context) -> Result<Value, Error>,
        event: &mut impl FnMut(&str, Value) -> Result<(), Error>,
    ) -> Result<(), Error> {
        let Frame {
            mode_enabled,
            rgb,
            frame_id,
            stamp,
            session,
            work_start,
        } = frame;
        let current = now();
        if !self.road {
            self.refresh_enabled(mode_enabled, current);
        }
        let admission =
            self.budget
                .admit(mode_enabled && self.enabled, session, current, work_start);
        match admission {
            Admission::Off => {
                if !self.road {
                    self.subscriber = None;
                }
                self.detector.reset();
                self.session.clear();
                return Ok(());
            }
            Admission::Skip => return Ok(()),
            _ => {}
        }
        if self.session != session {
            self.detector.reset();
            self.session = session.into();
        }
        let mut result = json!({"state":"unknown","reason":"signal_budget","box":null});
        if admission == Admission::Work {
            if self.subscriber.is_none() {
                let topics: &[&str] = if self.road { &SHARED } else { &TOPICS };
                self.subscriber = Some(SubMaster::for_runtime(topics, Options::default())?);
            }
            let sub = self.subscriber.as_mut().ok_or("brake subscriber absent")?;
            // Keep the brake read adjacent to inspection after a long signal pass.
            sub.update(Duration::ZERO)?;
            let fresh = TOPICS.iter().all(|name| {
                sub.state.topic(name).is_ok_and(|t| {
                    t.seen
                        && t.valid
                        && (0. ..=if *name == "liveCalibration" { 2. } else { 0.25 })
                            .contains(&(current - t.log_mono_time as f64 / 1e9))
                })
            });
            if fresh {
                result = match context(sub) {
                    Ok(context) => inspect(&mut self.detector, rgb, stamp, &context)?,
                    Err(_) => self.detector.unknown("invalid_context"),
                };
            } else {
                result = self.detector.unknown("stale_context");
            }
        } else {
            self.detector.reset();
        }
        let end = now();
        let elapsed = (end - current) * 1000.;
        if elapsed > 5. {
            result = self.detector.unknown("work_budget");
            self.budget.overrun(end);
        }
        let object = result
            .as_object_mut()
            .ok_or("brake result must be an object")?;
        object.extend(json!({"version":1,"frame_id":frame_id,"timestamp":stamp,"session":session,"work_ms":elapsed,"control_permission":false}).as_object().unwrap().clone());
        transport::write(
            self.output.as_deref().unwrap_or(Path::new(PATH)),
            &result,
            4096,
        )?;
        if current >= self.next_log {
            event("leadBrakeLights", result)?;
            self.next_log = current + 1.;
        }
        Ok(())
    }
}
fn context(sub: &SubMaster) -> Result<Context, Error> {
    macro_rules! read {
        ($name:literal,$variant:ident) => {
            match sub.state.topic($name)?.event()?.which()? {
                event::$variant(value) => value?,
                _ => return Err("brake topic variant mismatch".into()),
            }
        };
    }
    let radar = read!("radarState", RadarState);
    let lead = radar.get_lead_one()?;
    let model = read!("modelV2", ModelV2);
    let leads = model.get_leads_v3()?;
    if leads.is_empty() {
        return Err("brake vision lead absent".into());
    }
    let vision = leads.get(0);
    let x = vision.get_x()?;
    let y = vision.get_y()?;
    if x.is_empty() || y.is_empty() {
        return Err("brake vision position absent".into());
    }
    let car = read!("carState", CarState);
    let calibration = read!("liveCalibration", LiveCalibration);
    let rpy = calibration.get_rpy_calib()?;
    let height = calibration.get_height()?;
    if rpy.len() != 3 || height.is_empty() {
        return Err("brake calibration shape".into());
    }
    Ok(Context {
        lead: lead.get_status(),
        radar: lead.get_radar(),
        id: i64::from(lead.get_radar_track_id()),
        distance: f64::from(lead.get_d_rel()),
        lateral: -f64::from(lead.get_y_rel()),
        probability: f64::from(vision.get_prob()),
        vision_x: f64::from(x.get(0)),
        vision_y: f64::from(y.get(0)),
        yaw: f64::from(car.get_yaw_rate()),
        steer: f64::from(car.get_steering_angle_deg()),
        speed: f64::from(car.get_v_ego()),
        calibrated: calibration.get_cal_status()? == live_calibration_data::Status::Calibrated,
        height: f64::from(height.get(0)),
        rpy: [
            f64::from(rpy.get(0)),
            f64::from(rpy.get(1)),
            f64::from(rpy.get(2)),
        ],
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn suspension_needs_fresh_plan_and_mainline_including_jc_exit() {
        let yes = RoadSample {
            valid: true,
            stamp: 10.,
            flag: true,
        };
        let no = RoadSample { flag: false, ..yes };
        assert!(mainline_at(10.05, Some(yes), Some(yes)));
        assert!(!mainline_at(10.05, Some(no), Some(yes))); // JC with planner continuity
        assert!(!mainline_at(10.05, Some(no), Some(no))); // off ramp
        assert!(!mainline_at(10.05, Some(yes), Some(no)));
        for unavailable in [
            None,
            Some(RoadSample {
                valid: false,
                ..yes
            }),
            Some(RoadSample { stamp: 9.7, ..yes }),
            Some(RoadSample { stamp: 10.2, ..yes }),
        ] {
            assert!(!mainline_at(10.05, unavailable, Some(yes)));
            assert!(!mainline_at(10.05, Some(yes), unavailable));
        }
        assert!(!mainline_at(10.11, Some(yes), Some(yes)));
        assert!(mainline_at(
            10.11,
            Some(RoadSample {
                stamp: 10.10,
                ..yes
            }),
            Some(yes)
        ));
    }

    #[test]
    fn park_rests_until_the_brake_or_the_gear() {
        assert_eq!(rest(true, false, false), Some("Park"));
        assert_eq!(rest(true, false, true), Some("Park"));
        assert_eq!(rest(true, true, false), None, "the shift comes next");
        assert_eq!(rest(false, false, false), None);
        assert_eq!(rest(false, true, true), Some("Mainline"));
        // parked() is never true without both.
        for topics in [&ROAD[..], &SHARED[..]] {
            assert!(["carState", "selfdriveState"]
                .iter()
                .all(|name| topics.contains(name)));
        }
    }

    #[test]
    fn standing_needs_can_drive_standstill_and_no_gas() {
        assert!(standing(true, true, true, 0.));
        assert!(!standing(false, true, true, 0.));
        assert!(!standing(true, false, true, 0.));
        assert!(!standing(true, true, false, 0.));
        assert!(!standing(true, true, true, 0.2));
    }

    #[test]
    fn first_in_line_from_the_standstill_until_it_has_left() {
        assert!(!still_first(false, 1.));
        assert!(still_first(false, 0.));
        assert!(still_first(true, 1.));
        assert!(!still_first(true, 1.5));
        assert!(!still_first(true, f64::NAN));
    }

    #[test]
    fn only_a_finished_calibration_gives_a_horizon() {
        // Positive pitch: the road ahead appears above the image centre.
        let v = road_down(true, &[0., 0.02, 0.]).unwrap();
        assert!((v[0] - 0.02_f64.sin()).abs() < 1e-9 && v[1] == 0. && v[2] > 0.999);
        assert_eq!(road_down(false, &[0., 0.02, 0.]), None);
        assert_eq!(road_down(true, &[0., 0.02]), None);
        assert_eq!(road_down(true, &[0., f64::NAN, 0.]), None);
        assert_eq!(Runtime::default().horizon(false), None);
    }

    #[test]
    fn off_never_creates_subscriptions_or_output_and_busy_never_decodes_images() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("result.json");
        let params = Params::open(&dir.path().join("params"), "brake-off").unwrap();
        params.put("LeadBrakeLights", b"0").unwrap();
        let mut worker = Runtime {
            params: Some(params),
            output: Some(path.clone()),
            ..Runtime::default()
        };
        // Invalid pixels prove these branches do not enter conversion/detection.
        let rgb = Rgb {
            width: 0,
            height: 0,
            data: vec![],
        };
        let mut events = Vec::new();
        for _ in 0..50_000 {
            worker.update(
                Frame {
                    mode_enabled: true,
                    rgb: &rgb,
                    frame_id: 1,
                    stamp: now(),
                    session: "s",
                    work_start: now(),
                },
                &mut |name, value| {
                    events.push((name.to_owned(), value));
                    Ok(())
                },
            );
        }
        assert!(events.is_empty());
        assert!(!path.exists());
        assert!(worker.subscriber.is_none());
        worker.enabled = true;
        worker.next_parameter = now() + 10.;
        worker.update(
            Frame {
                mode_enabled: true,
                rgb: &rgb,
                frame_id: 2,
                stamp: now(),
                session: "s",
                work_start: now() - 0.1,
            },
            &mut |_, _| Ok(()),
        );
        let value: Value = serde_json::from_slice(&std::fs::read(&path).unwrap()).unwrap();
        assert_eq!(value["state"], "unknown");
        assert_eq!(value["reason"], "signal_budget");
        assert_eq!(value["control_permission"], false);
        assert!(worker.subscriber.is_none());
        let modified = std::fs::metadata(&path).unwrap().modified().unwrap();
        worker.update(
            Frame {
                mode_enabled: true,
                rgb: &rgb,
                frame_id: 3,
                stamp: now(),
                session: "s",
                work_start: now() - 0.1,
            },
            &mut |_, _| panic!("10 Hz budget ignored"),
        );
        assert_eq!(
            std::fs::metadata(&path).unwrap().modified().unwrap(),
            modified
        );
        worker.update(
            Frame {
                mode_enabled: false,
                rgb: &rgb,
                frame_id: 4,
                stamp: now(),
                session: "s",
                work_start: now(),
            },
            &mut |_, _| panic!("OFF must be lazy"),
        );
        assert!(worker.session.is_empty());
        assert!(worker.subscriber.is_none());
    }
}
