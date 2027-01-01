pub mod alt_head_unit;
pub mod burst;
pub mod carnival;
pub mod curve;
pub mod ev4_section;
mod events;
mod limits;
mod merge_guard;
mod navi_turn;
pub mod policy;
mod profile;
mod pv5;
mod road_horizon;
pub mod section_average;
pub mod speedcam;
pub mod tbt;
use super::{parameters::setting_int, wire::Values, Error};
use openpilot_params::Params;
pub use profile::{EventType, Profile};

#[derive(Clone, Debug)]
pub struct Event {
    pub id: u64,
    pub kind: EventType,
    pub speed: f64,
    pub subtype: u8,
    pub target: f64,
    pub cancelled: bool,
    /// Bumps: the nearest announcement, and whether one came again from nearer.
    pub min_offset: f64,
    pub reconfirmed: bool,
}

#[derive(Default, Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Output {
    pub speed_limit: f64,
    pub speed_limit_distance: f64,
    pub bump_distance: f64,
    pub school_zone: bool,
    pub active: bool,
    pub section_active: bool,
    pub available: bool,
    pub speed: f64,
    pub curve: curve::CurveOutput,
    /// carState.vehicleNaviControlledAccessRoad (joongyu01 carstate.py).
    #[serde(default)]
    pub controlled_access_road: bool,
    /// carState.vehicleNaviExitPoints: (source, side, distance m, length m).
    #[serde(default)]
    pub exit_points: Vec<(u8, u8, f64, f64)>,
    /// carState.vehicleNaviTurn* from the stock TBT (0x2A3).
    #[serde(default)]
    pub tbt: tbt::TbtOutput,
}

pub struct Input<'a> {
    pub hda: Option<&'a Values>,
    pub position: Option<&'a Values>,
    pub segment: Option<&'a Values>,
    /// PV5 0x099, used only for the curve route state.
    pub curve_segment: Option<&'a Values>,
    pub profile: Option<&'a Values>,
    /// Alternate eight-byte PROLONG profile on 0x4B8, selected by receipt.
    pub profile_4b8: Option<&'a Values>,
    pub status: Option<&'a Values>,
    /// Limit and warning code of a 24-byte 0x380.
    pub status_codes: Option<ev4_section::Status>,
    pub alt: alt_head_unit::AltInput,
    pub proshort: Option<&'a Values>,
    pub proshort_4b7: Option<&'a Values>,
    pub ramp: Option<&'a Values>,
    pub ramp_4b0: Option<&'a Values>,
    pub stub: Option<&'a Values>,
    /// Every stub frame accepted in this CAN update with its receipt time.
    pub stub_batch: &'a [(u64, Values)],
    /// Last stock TBT frame of the optional 0x2A3 receiver.
    pub tbt: Option<&'a tbt::Frame>,
    /// Every SEGMENT frame accepted in this CAN update (ADASIS turns).
    pub segment_batch: &'a [(u64, Values)],
    /// The SEGMENT and STUB bursts pair with their receipts.
    pub turn_aligned: bool,
    pub v_ego: f64,
    pub yaw_rate: f64,
    pub profile_timestamp: u64,
    /// Second slot of this same primary profile, never a separate receipt.
    pub profile_slot1: Option<Profile>,
    pub profile_4b8_timestamp: u64,
    pub position_timestamp: u64,
    pub segment_timestamp: u64,
    pub hda_timestamp: u64,
    pub status_timestamp: u64,
    pub proshort_timestamp: u64,
    pub proshort_4b7_timestamp: u64,
    pub ramp_timestamp: u64,
    pub ramp_4b0_timestamp: u64,
    pub stub_timestamp: u64,
    pub proshort_4b7_size: usize,
    pub ramp_4b0_size: usize,
    pub blinkers: [bool; 2],
    pub last_update: u64,
    pub pt_timeout: bool,
    pub alt_timeout: bool,
    pub hda_size: usize,
    pub status_size: usize,
    pub metric: bool,
}

pub struct Navigation {
    pub camera_policy: speedcam::SpeedcamPolicy,
    /// KIA_PV5: wrapped 0x364/0x093 with the 0x380 section status.
    pub wrapped: bool,
    /// KIA_EV4 (carrot 693efb885/e48fff204): wrapped 0x364/0x099/0x093;
    /// its 0x363 position is not read.
    pub ev4: bool,
    pub total_distance: f64,
    pub speed_limit_distance: f64,
    pub distance_time: f64,
    pub mode: i32,
    pub school_control: bool,
    pub params_counter: u32,
    pub events: Vec<Event>,
    pub segment_timestamp: u64,
    pub profile_timestamp: u64,
    pub profile_4b8_timestamp: u64,
    pub available: bool,
    pub route_reset_timestamp: u64,
    pub route_state: u8,
    pub route_path: Option<u8>,
    pub road_class: u8,
    pub road_horizon: road_horizon::RoadHorizon,
    pub camera_target: Option<f64>,
    pub camera_event: Option<Event>,
    pub camera_speed: f64,
    pub camera_status_target: Option<f64>,
    pub speed_zone_active: bool,
    pub speed_zone_speed: f64,
    /// EV4: 0x380 confirmed the zone and holds it.
    pub speed_zone_uses_status: bool,
    speed_zone_lost: Option<u64>,
    pub ev4_section: ev4_section::Sections,
    pub alt: alt_head_unit::AltHeadUnit,
    on_controlled_access: bool,
    /// EV4: a kind-7 profile of this limit is a section now.
    section_alert: Option<f64>,
    /// VehicleNaviSectionAvgControl: 0 holds the section cap through the zone.
    pub section_avg_control: bool,
    pub merge: merge_guard::MergeGuard,
    /// The 0x4B4 section started right after a merge without a start camera.
    pub section_merge_ignored: bool,
    pub prev_range_active: bool,
    /// Timestamp of the first zero 0x4B4 sample while the old warning persists.
    section_exit_sample: Option<u64>,
    /// A continuous HDA warning outlived the section and its passed camera.
    section_warning_tail: bool,
    pub school_active: bool,
    pub school_start_distance: f64,
    pub school_uses_status: bool,
    /// EV4: the 30 km/h of 0x380 confirmed the school zone, not a map warning.
    pub school_uses_navi_status: bool,
    school_lost: Option<u64>,
    pub pv5_section_previous: bool,
    pub pv5_completed_speed: f64,
    pub curve: curve::CurveState,
    pub tbt: tbt::Tbt,
    navi_turn: navi_turn::NaviTurn,
    next_event: u64,
}

impl Navigation {
    pub fn new(wrapped: bool, ev4: bool, settings: &Params) -> Result<Self, Error> {
        let mut nav = Self::with(
            wrapped,
            ev4,
            f64::from(setting_int(settings, "VehicleSpeedCameraDistanceTime")?.clamp(10, 200))
                / 10.,
            setting_int(settings, "VehicleNaviCanControl")?.clamp(0, 3),
            settings.get_bool("VehicleNaviSchoolZoneControl")?,
        );
        nav.curve.config = curve::CurveConfig::read(settings)?;
        nav.section_avg_control = settings.get_bool("VehicleNaviSectionAvgControl")?;
        Ok(nav)
    }

    fn with(wrapped: bool, ev4: bool, distance_time: f64, mode: i32, school_control: bool) -> Self {
        Self {
            camera_policy: speedcam::SpeedcamPolicy::default(),
            wrapped,
            ev4,
            total_distance: 0.,
            speed_limit_distance: 0.,
            distance_time,
            mode,
            school_control,
            params_counter: 0,
            events: Vec::with_capacity(32),
            segment_timestamp: 0,
            profile_timestamp: 0,
            profile_4b8_timestamp: 0,
            available: false,
            route_reset_timestamp: 0,
            route_state: 0,
            route_path: None,
            road_class: 7,
            road_horizon: road_horizon::RoadHorizon::default(),
            camera_target: None,
            camera_event: None,
            camera_speed: 0.,
            camera_status_target: None,
            speed_zone_active: false,
            speed_zone_speed: 0.,
            speed_zone_uses_status: false,
            speed_zone_lost: None,
            ev4_section: ev4_section::Sections::default(),
            alt: alt_head_unit::AltHeadUnit::default(),
            on_controlled_access: false,
            section_alert: None,
            section_avg_control: false,
            merge: merge_guard::MergeGuard::default(),
            section_merge_ignored: false,
            prev_range_active: false,
            section_exit_sample: None,
            section_warning_tail: false,
            school_active: false,
            school_start_distance: 0.,
            school_uses_status: false,
            school_uses_navi_status: false,
            school_lost: None,
            pv5_section_previous: false,
            pv5_completed_speed: 0.,
            curve: curve::CurveState::default(),
            tbt: tbt::Tbt::default(),
            navi_turn: navi_turn::NaviTurn::default(),
            next_event: 0,
        }
    }

    pub fn controlled_access(&self, input: &Input<'_>) -> bool {
        let link = input
            .hda
            .and_then(|data| data.get("LinkClass"))
            .copied()
            .unwrap_or(0.);
        [1., 2., 3.].contains(&link) || [1, 2].contains(&self.road_class)
    }

    pub fn clear_events(&mut self) {
        self.section_exit_sample = None;
        self.section_warning_tail = false;
        self.camera_policy.clear();
        self.events.clear();
        self.camera_target = None;
        self.camera_event = None;
        self.ev4_section.route_reset();
    }
    pub fn clear_school(&mut self) {
        self.school_active = false;
        self.school_start_distance = self.total_distance;
        self.school_uses_status = false;
        self.school_uses_navi_status = false;
        self.school_lost = None;
    }
    pub fn clear_speed_zone(&mut self) {
        self.section_exit_sample = None;
        self.speed_zone_active = false;
        self.speed_zone_speed = 0.;
        self.speed_zone_uses_status = false;
        self.speed_zone_lost = None;
        self.section_merge_ignored = false;
    }
    pub fn clear_route_filtered(&mut self) {
        if self.mode < 2 {
            return;
        }
        self.section_exit_sample = None;
        self.section_warning_tail = false;
        self.events.retain(|event| match event.kind {
            EventType::Camera | EventType::School => self.mode == 2,
            EventType::Bump => false,
            EventType::SpeedZone => true,
        });
        if self
            .camera_event
            .as_ref()
            .is_some_and(|cached| !self.events.iter().any(|event| event.id == cached.id))
        {
            self.camera_event = None;
            self.camera_target = None;
        }
        if self.mode == 3 {
            self.clear_speed_zone();
        }
    }

    /// Where a camera warning that starts now is taken to end. EV4 0x364 warns speed * 7.6 m
    /// before the camera (16 logged warnings of 60 to 100 km/h).
    fn camera_warning_target(&self, speed: f64) -> f64 {
        let lead = if self.ev4 {
            self.distance_time.max(7.6)
        } else {
            self.distance_time
        };
        self.total_distance + speed * lead
    }

    pub fn refresh(&mut self, settings: &Params) -> Result<bool, Error> {
        self.params_counter += 1;
        if self.params_counter < 100 {
            return Ok(false);
        }
        self.params_counter = 0;
        let distance_time =
            f64::from(setting_int(settings, "VehicleSpeedCameraDistanceTime")?.clamp(10, 200))
                / 10.;
        let changed = distance_time != self.distance_time;
        self.distance_time = distance_time;
        if changed && self.camera_status_target.is_some() {
            self.camera_status_target = Some(self.camera_warning_target(self.camera_speed));
        }
        let mode = setting_int(settings, "VehicleNaviCanControl")?.clamp(0, 3);
        if mode != self.mode {
            self.mode = mode;
            if mode == 0 {
                self.clear_events();
                self.ev4_section.clear();
                self.clear_speed_zone();
            } else if mode >= 2 {
                self.clear_route_filtered();
            }
        }
        let school = settings.get_bool("VehicleNaviSchoolZoneControl")?;
        if school != self.school_control {
            self.school_control = school;
            if !school {
                self.clear_school();
            }
        }
        self.curve.config = curve::CurveConfig::read(settings)?;
        self.section_avg_control = settings.get_bool("VehicleNaviSectionAvgControl")?;
        Ok(changed)
    }

    /// joongyu01 `_update_vehicle_navi_events`: after the section/bump/ramp decisions (which
    /// need the explicit TBT), selected-route ADASIS turns become an ATC input (source 2).
    pub fn update_turn(&mut self, input: &Input<'_>, output: &mut Output) {
        let (link_class, _, hda_fresh) =
            curve::hda_state(input.hda, input.hda_timestamp, input.last_update);
        let turn = self.navi_turn.update(&navi_turn::TurnInput {
            now: input.last_update,
            distance: self.total_distance,
            hda_fresh,
            link_class,
            tbt_present: output.tbt.source == 1,
            position: input
                .position
                .map(|values| (input.position_timestamp, values)),
            aligned: input.turn_aligned,
            segments: input.segment_batch,
            stubs: input.stub_batch,
        });
        if output.tbt.source == 0 {
            output.tbt.source = 2;
            if let Some((side, distance)) = turn {
                output.tbt.turn_info = i8::try_from(side).unwrap_or(0);
                output.tbt.distance = distance;
            }
        }
    }
}

#[cfg(test)]
mod ev4_tests {
    use super::{EventType, Input, Navigation, Output, Profile, Values};

    fn input<'a>(segment: Option<&'a Values>, segment_ts: u64, hda_ts: u64) -> Input<'a> {
        Input {
            hda: None,
            position: None,
            segment,
            curve_segment: None,
            profile: None,
            profile_slot1: None,
            profile_4b8: None,
            status: None,
            status_codes: None,
            alt: Default::default(),
            proshort: None,
            proshort_4b7: None,
            ramp: None,
            ramp_4b0: None,
            stub: None,
            stub_batch: &[],
            tbt: None,
            segment_batch: &[],
            turn_aligned: true,
            v_ego: 0.,
            yaw_rate: 0.,
            profile_timestamp: 0,
            profile_4b8_timestamp: 0,
            position_timestamp: 0,
            segment_timestamp: segment_ts,
            hda_timestamp: hda_ts,
            status_timestamp: 0,
            proshort_timestamp: 0,
            proshort_4b7_timestamp: 0,
            ramp_timestamp: 0,
            ramp_4b0_timestamp: 0,
            stub_timestamp: 0,
            proshort_4b7_size: 0,
            ramp_4b0_size: 0,
            blinkers: [false, false],
            last_update: segment_ts.max(hda_ts),
            pt_timeout: false,
            alt_timeout: false,
            hda_size: 0,
            status_size: 0,
            metric: true,
        }
    }

    fn segment(bytes: [u8; 8]) -> Values {
        (1..=8)
            .map(|i| (format!("BYTE_{i}").into(), f64::from(bytes[i - 1])))
            .collect()
    }

    #[test]
    fn slot1_uses_the_primary_timestamp_and_route_filter() {
        assert!(Profile::slot1(&[0; 24]).is_none());
        assert!(Profile::slot1(&[0xff; 24]).is_none());
        assert!(Profile::slot1(&[7; 23]).is_none());
        let padding = Values::default();
        for (wrapped, ev4) in [(false, true), (true, false)] {
            let mut nav = Navigation::with(wrapped, ev4, 3., 1, false);
            nav.total_distance = 200.;
            let mut frame = input(None, 0, 0);
            frame.profile = Some(&padding);
            let mut raw = [0xff; 24];
            raw[16..].copy_from_slice(&[0x92, 0, 0, 0, 0x48, 0xe3, 9, 4]);
            let branch = Profile::slot1(&raw).unwrap();
            assert_eq!((branch.path, branch.counter, branch.update), (9, 3, 1));
            frame.profile_slot1 = Some(branch);
            frame.profile_timestamp = 100;
            let mut output = Output::default();
            nav.update_events(&frame, &mut output, false).unwrap();
            assert!(nav.events.is_empty());

            raw[22] = 8;
            frame.profile_slot1 = Profile::slot1(&raw);
            frame.profile_timestamp = 200;
            nav.update_events(&frame, &mut output, false).unwrap();
            assert_eq!(nav.events.len(), 1);
            let event = &nav.events[0];
            assert_eq!(event.kind, EventType::Camera);
            assert_eq!((event.speed, event.subtype, event.target), (40., 2, 1040.));
            nav.total_distance += 100.;
            nav.update_events(&frame, &mut output, false).unwrap();
            assert_eq!(nav.events.len(), 1);
            assert_eq!(nav.events[0].target, 1040.);
        }
    }

    #[test]
    fn ev4_stock_navigation_is_available_from_its_hda_info() {
        for (ev4, expected) in [(true, true), (false, false)] {
            let mut navigation = Navigation::with(false, ev4, 3., 1, false);
            let mut output = Output::default();
            navigation
                .update_events(&input(None, 0, 1_000), &mut output, false)
                .expect("update");
            assert_eq!(output.available, expected, "ev4 {ev4}");
        }
    }

    #[test]
    fn padding_does_not_renew_or_reset_the_route() {
        // BYTE_3 bit 6 is route state 1 (on route); path 8 keeps the curve route alive.
        let route = segment([0, 0, 0x41, 0, 0, 0, 0, 0]);
        let padding = segment([0xff; 8]);
        // joongyu01 b428e03fb: the legacy 0x4B9 padding is ignored like EV4's.
        for ev4 in [true, false] {
            let mut navigation = Navigation::with(false, ev4, 3., 1, false);
            navigation
                .update_route(&input(Some(&route), 100, 0))
                .expect("route");
            assert_eq!(navigation.route_state, 1);
            navigation
                .update_route(&input(Some(&padding), 200, 0))
                .expect("padding");
            assert_eq!(navigation.segment_timestamp, 100, "ev4 {ev4}");
            assert_eq!(navigation.route_state, 1, "ev4 {ev4}");
            assert_eq!(navigation.curve.route_state, 1, "ev4 {ev4}");
        }
    }

    #[test]
    fn curve_route_reset_does_not_touch_camera_route_reset() {
        // route 1 with path index 0 and route 3 reset the curve input only; the
        // camera/bump filter keeps resetting on recalculation (route 2) alone.
        let path0 = segment([0, 0, 0x40, 0, 0, 0, 0, 0]);
        let invalid = segment([0, 0, 0xC0, 0, 0, 0, 0, 0]);
        let recalc = segment([0, 0, 0x80, 0, 0, 0, 0, 0]);
        let mut navigation = Navigation::with(false, false, 3., 1, false);
        navigation
            .update_route(&input(Some(&path0), 100, 0))
            .expect("path0");
        navigation
            .update_route(&input(Some(&invalid), 200, 0))
            .expect("invalid");
        assert_eq!(navigation.route_reset_timestamp, 0);
        assert_eq!(navigation.curve.route_reset_timestamp, 200);
        navigation
            .update_route(&input(Some(&recalc), 300, 0))
            .expect("recalc");
        assert_eq!(navigation.route_reset_timestamp, 300);
    }

    fn camera_profile(offset: f64) -> Values {
        // PROLONG type 16, value (speed code 13 → 60 km/h) << 4 | kind 1, offset ahead.
        [
            ("PROLONG_VALUE", f64::from((13u32 << 4) | 1)),
            ("PROLONG_OFFSET", offset),
            ("PROLONG_PATH_INDEX", 0.),
            ("PROLONG_PROFILE_TYPE", 16.),
        ]
        .into_iter()
        .map(|(k, v)| (k.into(), v))
        .collect()
    }

    #[test]
    fn alternate_profile_is_received_on_all_variants() {
        let bump = values(&[
            ("PROLONG_VALUE", 6.),
            ("PROLONG_OFFSET", 317.),
            ("PROLONG_PATH_INDEX", 8.),
            ("PROLONG_PROFILE_TYPE", 16.),
        ]);
        for (wrapped, ev4) in [(false, false), (false, true), (true, false)] {
            let mut nav = Navigation::with(wrapped, ev4, 3., 1, false);
            let mut frame = input(None, 0, 0);
            frame.profile_4b8 = Some(&bump);
            frame.profile_4b8_timestamp = 500;
            let mut output = Output::default();
            nav.update_events(&frame, &mut output, false).unwrap();
            assert!(output.available && output.active);
            assert_eq!(output.bump_distance, 317.);
            nav.total_distance += 100.;
            nav.update_events(&frame, &mut output, false).unwrap();
            assert_eq!(output.bump_distance, 217.);
            assert_eq!(nav.events.len(), 1);
        }
    }

    #[test]
    fn newest_profile_controls_the_zone_regardless_of_address() {
        let zone = |value| {
            values(&[
                ("PROLONG_VALUE", value),
                ("PROLONG_OFFSET", 0.),
                ("PROLONG_PROFILE_TYPE", 16.),
            ])
        };
        let primary = zone(215.); // 0xd7, 60 km/h
        let alternate = zone(183.); // 0xb7, 50 km/h
        for (ts, alt_ts, expected) in [(1, 2, 50.), (2, 1, 60.), (1, 1, 50.)] {
            let mut nav = Navigation::with(false, false, 3., 1, false);
            let mut frame = input(None, 0, 0);
            frame.profile = Some(&primary);
            frame.profile_timestamp = ts;
            frame.profile_4b8 = Some(&alternate);
            frame.profile_4b8_timestamp = alt_ts;
            let mut output = Output {
                speed_limit: 50.,
                ..Output::default()
            };
            nav.update_events(&frame, &mut output, true).unwrap();
            assert_eq!(nav.speed_zone_speed, expected);
        }
    }

    fn values(pairs: &[(&str, f64)]) -> Values {
        pairs.iter().map(|&(k, v)| (k.into(), v)).collect()
    }

    fn segment_raw(raw: u64) -> Values {
        segment(raw.to_le_bytes())
    }

    #[test]
    fn mode_1_rejects_off_path_profiles() {
        // (route path, ev4, profile path, accepted)
        for (route, ev4, path, expected) in [
            (Some(8), false, 8, true),
            (Some(8), false, 0, true),
            (Some(8), false, 9, false),
            (None, false, 9, true),
            (None, true, 9, false),
            (None, false, 63, false),
        ] {
            let mut navigation = Navigation::with(false, ev4, 3., 1, false);
            navigation.route_path = route;
            navigation.route_state = u8::from(route.is_some());
            let profile = Profile {
                value: 6,
                offset: 300,
                counter: 0,
                update: 0,
                path,
                profile_type: 16,
            };
            assert_eq!(
                navigation.profile_allowed(EventType::Bump, profile),
                expected,
                "route {route:?} ev4 {ev4} path {path}"
            );
        }
    }

    // joongyu01 test_ev4_far_lookahead_frc1_segment_does_not_clear_surface_bump, legacy layout.
    #[test]
    fn far_freeway_segment_keeps_the_surface_road_and_its_bump() {
        let hda = values(&[("LinkClass", 0.0), ("Frwinfo", 0.0)]);
        let position = values(&[("POS_RANGE_AVG_SPEED", 0.0)]);
        let surface_now = segment_raw((8 << 13) | (1 << 22) | (5 << 24));
        let freeway_far = segment_raw(1248 | (8 << 13) | (1 << 22) | (1 << 24));
        let bump = values(&[
            ("PROLONG_VALUE", 6.0),
            ("PROLONG_OFFSET", 350.0),
            ("PROLONG_PATH_INDEX", 8.0),
            ("PROLONG_PROFILE_TYPE", 16.0),
        ]);
        let mut navigation = Navigation::with(false, false, 3., 1, false);
        navigation.total_distance = 4900.0;
        let mut first = input(Some(&surface_now), 1_000_000_000, 1_000_000_000);
        first.hda = Some(&hda);
        first.position = Some(&position);
        first.position_timestamp = 1_000_000_000;
        first.profile = Some(&bump);
        first.profile_timestamp = 1_000_000_000;
        let mut output = Output::default();
        navigation
            .update_events(&first, &mut output, false)
            .expect("first");
        assert_eq!(navigation.road_class, 5);
        assert!(!output.controlled_access_road);
        assert!((output.bump_distance - 350.0).abs() < 1e-9);

        navigation.total_distance = 4947.0;
        let mut second = input(Some(&freeway_far), 2_000_000_000, 2_000_000_000);
        second.hda = Some(&hda);
        second.position = Some(&position);
        second.position_timestamp = 2_000_000_000;
        let mut output = Output::default();
        navigation
            .update_events(&second, &mut output, false)
            .expect("second");
        assert_eq!(navigation.road_class, 5);
        assert!(!output.controlled_access_road);
        assert!((output.bump_distance - 303.0).abs() < 1e-9);

        // Reaching the FRC 1 segment (4947 + 1248 m) changes the road class.
        navigation.total_distance = 6200.0;
        let mut third = input(Some(&freeway_far), 2_000_000_000, 3_000_000_000);
        third.hda = Some(&hda);
        third.position = Some(&position);
        third.position_timestamp = 3_000_000_000;
        let mut output = Output::default();
        navigation
            .update_events(&third, &mut output, false)
            .expect("third");
        assert_eq!(navigation.road_class, 1);
        assert!(output.controlled_access_road);
    }

    // joongyu01 test_ev4_atc_controlled_access_requires_fresh_road_evidence, legacy layout.
    #[test]
    fn controlled_access_road_needs_fresh_road_evidence() {
        let freeway = values(&[("LinkClass", 1.0)]);
        let surface = values(&[("LinkClass", 0.0)]);
        let local = values(&[("LinkClass", 5.0)]);
        let position = values(&[("POS_RANGE_AVG_SPEED", 0.0)]);
        let arterial = segment_raw((8 << 13) | (1 << 22) | (2 << 24));
        let mut navigation = Navigation::with(false, false, 3., 1, false);

        let mut live = input(None, 0, 1_000_000_000);
        live.hda = Some(&freeway);
        let mut output = Output::default();
        navigation
            .update_events(&live, &mut output, false)
            .expect("live");
        assert!(output.controlled_access_road);

        let mut stale = input(None, 0, 1_000_000_000);
        stale.hda = Some(&freeway);
        stale.last_update = 4_000_000_000;
        let mut output = Output::default();
        navigation
            .update_events(&stale, &mut output, false)
            .expect("stale");
        assert!(!output.controlled_access_road);

        let mut routed = input(Some(&arterial), 5_000_000_000, 5_000_000_000);
        routed.hda = Some(&surface);
        routed.position = Some(&position);
        routed.position_timestamp = 5_000_000_000;
        let mut output = Output::default();
        navigation
            .update_events(&routed, &mut output, false)
            .expect("routed");
        assert!(output.controlled_access_road);

        let mut old_route = input(Some(&arterial), 5_000_000_000, 8_000_000_000);
        old_route.hda = Some(&local);
        let mut output = Output::default();
        navigation
            .update_events(&old_route, &mut output, false)
            .expect("old route");
        assert!(!output.controlled_access_road);
    }

    const S: u64 = 1_000_000_000;

    fn section_step<'a>(position: &'a Values, at: u64) -> Input<'a> {
        let mut step = input(None, 0, at);
        step.position = Some(position);
        step.position_timestamp = at;
        step
    }

    /// One CAN-FD cycle as state_navigation runs it: events, then the speed-limit distance.
    fn cycle(navigation: &mut Navigation, step: &Input<'_>, limit: f64, camera: bool) -> Output {
        let mut output = Output {
            speed_limit: limit,
            ..Output::default()
        };
        let camera = navigation
            .update_events(step, &mut output, camera)
            .expect("events")
            || camera;
        navigation.speed_limit(&mut output, step, camera, 30., false);
        output
    }

    #[test]
    fn a_single_zero_position_does_not_release_the_section_or_forget_the_camera() {
        let outside = values(&[("POS_RANGE_AVG_SPEED", 0.)]);
        let inside = values(&[("POS_RANGE_AVG_SPEED", 99.)]);
        let mut nav = Navigation::with(false, false, 6., 1, false);
        nav.section_avg_control = true;
        nav.add_event(EventType::Camera, 100., 0, 600);
        cycle(&mut nav, &section_step(&outside, S), 100., true);
        nav.total_distance = 630.;
        assert!(cycle(&mut nav, &section_step(&inside, 2 * S), 100., true).section_active);
        nav.total_distance = 8000.;
        // Several carState updates may all see the same position frame.
        for dt in [0, 10_000_000, 20_000_000] {
            let mut step = section_step(&outside, 3 * S);
            step.last_update += dt;
            let out = cycle(&mut nav, &step, 100., true);
            assert!(out.section_active);
            assert_eq!(out.speed, 100.);
            assert!(nav.camera_event.is_some());
        }
        assert!(cycle(&mut nav, &section_step(&inside, 4 * S), 100., true).section_active);
        assert!(cycle(&mut nav, &section_step(&outside, 5 * S), 100., true).section_active);
        let confirmed = cycle(
            &mut nav,
            &section_step(&outside, 5 * S + 40_000_000),
            100.,
            true,
        );
        assert!(!confirmed.section_active);
        assert_eq!(confirmed.speed_limit_distance, 0.);
    }

    #[test]
    fn section_end_does_not_turn_a_passed_warning_into_a_new_camera() {
        let outside = values(&[("POS_RANGE_AVG_SPEED", 0.)]);
        let inside = values(&[("POS_RANGE_AVG_SPEED", 99.)]);
        for next in [false, true] {
            let mut nav = Navigation::with(false, false, 6., 1, false);
            nav.section_avg_control = true;
            nav.add_event(EventType::Camera, 100., 0, 600);
            let approach = cycle(&mut nav, &section_step(&outside, S), 100., true);
            assert!((approach.speed_limit_distance - 599.7).abs() < 1e-6);
            nav.total_distance = 630.;
            let entered = cycle(&mut nav, &section_step(&inside, 2 * S), 100., true);
            assert!(entered.section_active);
            nav.total_distance = 8000.;
            if next {
                nav.add_event(EventType::Camera, 100., 0, 1463);
            }
            // The same 0x4A3 warning persists beyond consecutive 0x4B4 zeros.
            let first = cycle(
                &mut nav,
                &section_step(&outside, 3 * S - 40_000_000),
                100.,
                true,
            );
            assert!(first.section_active);
            for i in 0..2 {
                let exit = cycle(&mut nav, &section_step(&outside, (3 + i) * S), 100., true);
                assert!(!exit.section_active);
                assert_eq!(exit.active, next);
                let expected = if next { 9463. - nav.total_distance } else { 0. };
                assert!((exit.speed_limit_distance - expected).abs() < 1e-6);
            }
            // A different limit, or a new rising edge, owns its own distance.
            if next {
                let lower = cycle(&mut nav, &section_step(&outside, 5 * S), 80., true);
                assert_eq!(lower.speed_limit, 80.);
                assert!(lower.speed_limit_distance > 400.);
            } else {
                cycle(&mut nav, &section_step(&outside, 5 * S), 100., false);
                let fresh = cycle(&mut nav, &section_step(&outside, 6 * S), 100., true);
                assert!(fresh.speed_limit_distance > 500.);
            }
        }
    }

    #[test]
    fn missing_position_or_an_unpassed_camera_is_not_a_completed_section_warning() {
        let inside = values(&[("POS_RANGE_AVG_SPEED", 100.)]);
        let outside = values(&[("POS_RANGE_AVG_SPEED", 0.)]);
        for case in [
            "timeout",
            "missing",
            "ahead",
            "updated",
            "disabled",
            "new_warning",
        ] {
            let mut nav = Navigation::with(false, false, 6., 1, false);
            nav.section_avg_control = case != "disabled";
            nav.add_event(EventType::Camera, 100., 0, 600);
            cycle(&mut nav, &section_step(&inside, S), 100., true);
            nav.total_distance = if case == "ahead" { 590. } else { 8000. };
            let mut step = section_step(&outside, 3 * S);
            match case {
                "timeout" => step.position_timestamp = S,
                "missing" => step.position = None,
                "updated" => nav.events[0].target = nav.total_distance + 200.,
                "new_warning" => {
                    cycle(&mut nav, &section_step(&inside, 2 * S), 100., false);
                }
                _ => {}
            }
            let output = cycle(&mut nav, &step, 100., true);
            assert!(!nav.section_warning_tail, "{case}");
            assert!(output.speed_limit_distance > 0., "{case}");
        }
    }

    // joongyu01 test_section_control_off_holds_section_but_clears_cam_after_entry_pass (0x4B4).
    #[test]
    fn section_off_holds_the_cap_without_the_virtual_camera_distance() {
        let outside = values(&[("POS_RANGE_AVG_SPEED", 0.0)]);
        let inside = values(&[("POS_RANGE_AVG_SPEED", 115.0)]);
        let mut navigation = Navigation::with(false, false, 6., 1, false);
        let approach = cycle(&mut navigation, &section_step(&outside, S), 110., true);
        assert!(!approach.section_active);
        assert!(approach.speed_limit_distance > 600.);
        navigation.total_distance = 700.;
        let entered = cycle(&mut navigation, &section_step(&inside, 2 * S), 110., true);
        assert!(navigation.speed_zone_active);
        assert!(entered.section_active && entered.active);
        assert_eq!(entered.speed, 110.);
        assert_eq!(entered.speed_limit_distance, 0.);
    }

    // joongyu01 test_section_control_off_holds_section_and_decelerates_only_for_upcoming_camera.
    #[test]
    fn section_off_decelerates_only_for_a_real_camera_ahead() {
        let inside = values(&[("POS_RANGE_AVG_SPEED", 110.0)]);
        let mut navigation = Navigation::with(false, false, 3., 1, false);
        navigation.total_distance = 5000.;
        navigation.add_event(EventType::Camera, 110., 1, 300);
        let ahead = cycle(&mut navigation, &section_step(&inside, S), 110., true);
        assert!(ahead.section_active && ahead.active);
        assert!((ahead.speed_limit_distance - 299.7).abs() < 1e-9);
        navigation.total_distance = 5305.;
        let passed = cycle(&mut navigation, &section_step(&inside, 2 * S), 110., true);
        assert!(passed.section_active && passed.active);
        assert_eq!(passed.speed_limit_distance, 0.);
    }

    // joongyu01 carstate.py `section_suppressed`: only a camera at the warning speed counts, so a
    // side-road camera at another speed neither decelerates nor hides the matching one behind it.
    #[test]
    fn section_off_skips_a_camera_ahead_at_another_speed() {
        let inside = values(&[("POS_RANGE_AVG_SPEED", 110.0)]);
        let mut navigation = Navigation::with(false, false, 3., 1, false);
        navigation.total_distance = 5000.;
        navigation.add_event(EventType::Camera, 80., 1, 100);
        let side = cycle(&mut navigation, &section_step(&inside, S), 110., true);
        assert!(side.section_active);
        assert_eq!(side.speed_limit, 110.);
        assert_eq!(side.speed_limit_distance, 0.);
        navigation.add_event(EventType::Camera, 110., 1, 300);
        let matched = cycle(&mut navigation, &section_step(&inside, 2 * S), 110., true);
        assert_eq!(matched.speed_limit, 110.);
        assert!((matched.speed_limit_distance - 299.7).abs() < 1e-9);
    }

    // joongyu01 test_section_control_toggle_mid_section_keeps_section_hold.
    #[test]
    fn section_average_toggle_mid_section_keeps_the_cap() {
        let inside = values(&[("POS_RANGE_AVG_SPEED", 115.0)]);
        let mut navigation = Navigation::with(false, false, 3., 1, false);
        navigation.section_avg_control = true;
        let on = cycle(&mut navigation, &section_step(&inside, S), 110., true);
        assert!(on.section_active);
        assert_eq!(on.speed, 110.);
        navigation.section_avg_control = false;
        let off = cycle(
            &mut navigation,
            &section_step(&inside, S + 10_000_000),
            110.,
            true,
        );
        assert!(off.section_active && off.active);
        assert_eq!(off.speed, 110.);
        assert_eq!(off.speed_limit_distance, 0.);
        navigation.section_avg_control = true;
        let again = cycle(
            &mut navigation,
            &section_step(&inside, S + 20_000_000),
            110.,
            true,
        );
        assert!(again.section_active);
        assert_eq!(again.speed, 110.);
    }

    #[test]
    fn section_joined_after_a_merge_without_a_start_camera_is_not_averaged() {
        let ramp = values(&[("LinkClass", 2.0)]);
        let freeway = values(&[("LinkClass", 1.0)]);
        let inside = values(&[("POS_RANGE_AVG_SPEED", 100.0)]);
        let mut navigation = Navigation::with(false, false, 3., 1, false);
        navigation.section_avg_control = true;
        let mut on_ramp = input(None, 0, S);
        on_ramp.hda = Some(&ramp);
        cycle(&mut navigation, &on_ramp, 0., false);
        navigation.total_distance = 100.;
        let mut merged = input(None, 0, 2 * S);
        merged.hda = Some(&freeway);
        cycle(&mut navigation, &merged, 0., false);
        assert!(navigation.merge.pending);
        // 200 m later the section average appears without a start-camera warning.
        navigation.total_distance = 300.;
        let mut joined = section_step(&inside, 3 * S);
        joined.hda = Some(&freeway);
        let output = cycle(&mut navigation, &joined, 100., false);
        assert!(navigation.section_merge_ignored);
        assert!(navigation.speed_zone_active);
        assert!(!output.section_active);
        // With the average control off the cap is held as before.
        navigation.section_avg_control = false;
        let mut held = section_step(&inside, 4 * S);
        held.hda = Some(&freeway);
        assert!(cycle(&mut navigation, &held, 100., false).section_active);
    }

    // joongyu01 `_update_pv5_navi_section`: the merge guard on the PV5 0x380 section edge, here
    // with the ramp-to-freeway change in the same frame as the edge.
    #[test]
    fn pv5_section_joined_after_a_merge_without_a_start_camera_is_not_averaged() {
        for merged in [true, false] {
            let mut navigation = Navigation::with(true, false, 3., 1, false);
            navigation.section_avg_control = true;
            let link = if merged { 2.0 } else { 1.0 };
            // (receipt, odometer, link class, HDA limit, MapSource, 0x380 section alert)
            let frames = [
                (S, 0.0, link, 0.0, 0.0, 0.0),
                (2 * S, 100.0, link, 0.0, 0.0, 0.0),
                (3 * S, 200.0, 1.0, 100.0, 2.0, 1.0),
            ];
            let mut output = Output::default();
            for (at, distance, link, limit, source, alert) in frames {
                let hda = values(&[
                    ("LinkClass", link),
                    ("SPEED_LIMIT", limit),
                    ("MapSource", source),
                ]);
                let status = values(&[("SECTION_ALERT", alert), ("SPEED_LIMIT", 100.0)]);
                let mut step = input(None, 0, at);
                step.hda = Some(&hda);
                step.hda_size = 16;
                step.status = Some(&status);
                step.status_timestamp = at;
                step.status_size = 24;
                navigation.total_distance = distance;
                output = cycle(&mut navigation, &step, limit, false);
            }
            assert!(navigation.speed_zone_active, "merged {merged}");
            assert_eq!(navigation.section_merge_ignored, merged);
            assert_eq!(output.section_active, !merged);
        }
    }

    #[test]
    fn range_average_510_or_511_is_not_a_section() {
        for (range, expected) in [(80.0, true), (255.0, true), (510.0, false), (511.0, false)] {
            let position = values(&[("POS_RANGE_AVG_SPEED", range)]);
            let mut navigation = Navigation::with(false, false, 3., 1, false);
            let mut step = input(None, 0, 1_000_000_000);
            step.position = Some(&position);
            step.position_timestamp = 1_000_000_000;
            let mut output = Output {
                speed_limit: 80.,
                ..Output::default()
            };
            navigation
                .update_events(&step, &mut output, true)
                .expect("update");
            assert_eq!(navigation.speed_zone_active, expected, "range {range}");
        }
    }

    #[test]
    fn pv5_segment_feeds_only_the_curve_route() {
        // route 1, path 8
        let route = segment([0, 0, 0x41, 0, 0, 0, 0, 0]);
        let mut navigation = Navigation::with(true, false, 3., 2, false);
        let mut pv5 = input(None, 100, 0);
        pv5.curve_segment = Some(&route);
        navigation.update_route(&pv5).expect("pv5");
        assert_eq!(navigation.curve.route_state, 1);
        assert_eq!(navigation.curve.path_index, Some(8));
        assert_eq!(navigation.route_path, None);
        assert_eq!(navigation.segment_timestamp, 0);
    }

    // joongyu01 `_is_alt_legacy_navi_arch`: after a 0x4B9 segment, 0x4B7/0x4B0 are not read.
    #[test]
    fn alt_4b7_and_4b0_are_ignored_on_a_4b9_car() {
        let curve = values(&[
            ("PROSHORT_PROFILE_TYPE", 1.0),
            ("PROSHORT_OFFSET", 200.0),
            ("PROSHORT_PATH_INDEX", 8.0),
            ("PROSHORT_DISTANCE", 50.0),
            ("PROSHORT_VALUE_0", 531.0),
        ]);
        let ramp = values(&[
            ("PROSHORT_PROFILE_TYPE", 1.0),
            ("PROSHORT_OFFSET", 200.0),
            ("PROSHORT_PATH_INDEX", 9.0),
            ("PROSHORT_DISTANCE", 5.0),
            ("PROSHORT_VALUE_0", 531.0),
        ]);
        // Route state 1 on path 8: the ramp path 9 would match it.
        let route = segment([0, 0, 0x41, 0, 0, 0, 0, 0]);
        // A 0x4DE that waits for its first position names the head unit.
        let waiting = Some((
            100,
            u64::from_le_bytes([0xff, 0x1f, 0xe0, 0xff, 0xff, 0xff, 0xff, 0xff]),
        ));
        for (segment_4b9, position_4de, curves) in [
            (None, waiting, 1),
            (None, None, 0),
            (Some(&route), waiting, 0),
        ] {
            let mut navigation = Navigation::with(false, false, 3., 1, false);
            let mut step = input(segment_4b9, 100, 0);
            step.alt.position_4de = position_4de;
            step.proshort_4b7 = Some(&curve);
            step.proshort_4b7_timestamp = 100;
            step.proshort_4b7_size = 8;
            step.ramp_4b0 = Some(&ramp);
            step.ramp_4b0_timestamp = 100;
            step.ramp_4b0_size = 8;
            navigation
                .update_events(&step, &mut Output::default(), false)
                .expect("update");
            assert_eq!(navigation.curve.curves.len(), curves);
            assert!(navigation.curve.ramp_curves.is_empty());
        }
    }
}
