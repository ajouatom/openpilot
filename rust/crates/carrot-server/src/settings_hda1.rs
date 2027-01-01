//! `visible_hda1` settings from joongyu01/carrot-wip-dev
//! server/services/settings.py: an HDA1 CCNC-only setting is listed only on
//! such a car (`Catalog::for_vehicle`), from CarParamsPersistent.
use crate::params::Backend;

// opendbc HyundaiFlags.
const CANFD_HDA2: u32 = 1;
const CAMERA_SCC: u32 = 1 << 3;
const CANFD: u32 = 1 << 13;

/// opendbc `is_hda1_ccnc` on serialized CarParams: a CAN-FD camera-SCC Hyundai
/// without CANFD_HDA2, which only the CanfdHDA2 setting sets (1 on the HDA2
/// I5 PE / IONIQ 9, 0 on the HDA1 Tucson / Sonata).
pub(crate) fn is_hda1_ccnc(car_params: &[u8]) -> bool {
    (|| {
        let reader = capnp::serialize::read_message(
            &mut std::io::Cursor::new(car_params),
            Default::default(),
        )
        .ok()?;
        let cp = reader
            .get_root::<openpilot_cereal::car_capnp::car_params::Reader<'_>>()
            .ok()?;
        Some(
            cp.get_brand().ok()?.to_str().ok()? == "hyundai"
                && cp.get_flags() & (CANFD | CAMERA_SCC | CANFD_HDA2) == CANFD | CAMERA_SCC,
        )
    })()
    .unwrap_or(false)
}

impl Backend {
    /// `current_hda1_ccnc`: false while the car is unknown.
    pub fn hda1_ccnc(&self) -> bool {
        self.native_params()
            .and_then(|params| params.get("CarParamsPersistent").ok().flatten())
            .is_some_and(|bytes| is_hda1_ccnc(&bytes))
    }
}

#[cfg(test)]
mod tests {
    //! server/tests/test_settings_schema.py: test_current_hda1_ccnc_reads_car_params,
    //! test_visible_hda1_shows_only_on_hda1_ccnc and the brand tests' `hda1_ccnc=True`.
    use super::*;
    use crate::{
        json_fields::{array, fields},
        settings::Catalog,
        settings_brand::{facts, Vehicle},
        Value,
    };

    fn car_params(brand: &str, flags: u32) -> Vec<u8> {
        let mut message = capnp::message::Builder::new_default();
        let mut cp = message.init_root::<openpilot_cereal::car_capnp::car_params::Builder<'_>>();
        cp.set_brand(brand);
        cp.set_flags(flags);
        capnp::serialize::write_message_to_words(&message)
    }

    #[test]
    fn hda1_ccnc_is_a_canfd_camera_scc_hyundai_without_hda2() {
        let hda1 = CANFD | CAMERA_SCC;
        assert!(is_hda1_ccnc(&car_params("hyundai", hda1)));
        // I5 PE / IONIQ 9 (CanfdHDA2=1)
        assert!(!is_hda1_ccnc(&car_params("hyundai", hda1 | CANFD_HDA2)));
        // radar SCC, no CCNC
        assert!(!is_hda1_ccnc(&car_params("hyundai", CANFD)));
        assert!(!is_hda1_ccnc(&car_params("toyota", hda1)));
        // unknown car: nothing stored, or bytes that are not CarParams
        assert!(!is_hda1_ccnc(b""));
        assert!(!is_hda1_ccnc(b"garbage"));
    }

    fn catalog() -> Catalog {
        let data = r#"{"params": [
            {"group": "g", "name": "Plain"},
            {"group": "g", "name": "Hda1Only", "visible_hda1": true},
            {"group": "g", "name": "NotOnGm", "hidden_brands": ["gm"]}],
          "menu": [{"id": "c", "ko": "c", "groups": [
            {"id": "m", "ko": "m", "params": ["Plain", "Hda1Only", "NotOnGm"]}]}]}"#;
        Catalog::from_data(Value::parse(data).unwrap()).unwrap()
    }

    fn on(catalog: &Catalog, brand: &str, hda1_ccnc: bool, device: &str) -> Catalog {
        let vehicle = Vehicle {
            brand: brand.into(),
            hda1_ccnc,
            device: device.into(),
            ..Default::default()
        };
        catalog.for_vehicle(&vehicle).unwrap()
    }

    /// (names in the group list, names in the menu, group count, menu count)
    fn listed(catalog: &Catalog) -> (Vec<String>, Vec<String>, Value, Value) {
        let names = |items: &Value, key: Option<&str>| -> Vec<String> {
            array(items)
                .unwrap()
                .iter()
                .map(|item| key.map_or(item, |key| item.get(key)).string().unwrap())
                .collect()
        };
        let (_, group) = &fields(&catalog.groups).unwrap()[0];
        let menu = &array(array(&catalog.categories).unwrap()[0].get("groups")).unwrap()[0];
        (
            names(group, Some("name")),
            names(array(menu.get("sections")).unwrap()[0].get("items"), None),
            array(&catalog.groups_list).unwrap()[0].get("count").clone(),
            menu.get("count").clone(),
        )
    }

    #[test]
    fn a_visible_hda1_setting_is_listed_only_on_an_hda1_ccnc_car() {
        let catalog = catalog();
        let all = ["Plain", "Hda1Only", "NotOnGm"];
        let (group, menu, count, menu_count) = listed(&on(&catalog, "hyundai", true, "tici"));
        assert_eq!(
            (group, menu),
            (
                all.map(String::from).to_vec(),
                all.map(String::from).to_vec()
            )
        );
        assert!(count.number_eq(3) && menu_count.number_eq(3));

        // Any other car, and a car not identified yet (no brand): hidden.
        for brand in ["hyundai", ""] {
            let (group, menu, count, menu_count) = listed(&on(&catalog, brand, false, "tici"));
            assert_eq!(group, ["Plain", "NotOnGm"]);
            assert_eq!(menu, ["Plain", "NotOnGm"]);
            assert!(count.number_eq(2) && menu_count.number_eq(2));
        }

        // The brand rule still applies on its own and together with visible_hda1.
        let (group, ..) = listed(&on(&catalog, "gm", true, "tici"));
        assert_eq!(group, ["Plain", "Hda1Only"]);
        let (group, menu, count, menu_count) = listed(&on(&catalog, "gm", false, "tici"));
        assert_eq!(
            (group, menu),
            (vec!["Plain".to_string()], vec!["Plain".to_string()])
        );
        assert!(count.number_eq(1) && menu_count.number_eq(1));
    }

    #[test]
    fn a_setting_without_use_on_the_device_leaves_its_menu() {
        let data = r#"{"params": [
            {"group": "g", "name": "Plain"},
            {"group": "g", "name": "BigScreen", "hidden_devices": ["mici"]}],
          "menu": [{"id": "c", "ko": "c", "groups": [
            {"id": "m", "ko": "m", "params": ["Plain", "BigScreen"]}]}]}"#;
        let catalog = Catalog::from_data(Value::parse(data).unwrap()).unwrap();
        for (device, names) in [
            ("mici", vec!["Plain"]),
            ("tici", vec!["Plain", "BigScreen"]),
            ("tizi", vec!["Plain", "BigScreen"]),
            ("unknown", vec!["Plain", "BigScreen"]),
        ] {
            let (group, menu, count, menu_count) = listed(&on(&catalog, "hyundai", false, device));
            assert_eq!(group, names, "{device}");
            assert_eq!(menu, names, "{device}");
            assert!(
                count.number_eq(names.len() as i64) && menu_count.number_eq(names.len() as i64)
            );
        }
    }

    /// The menu as it ships, on one car: (first-level, folded, hidden) names.
    fn shipped(vehicle: &Vehicle) -> [Vec<String>; 3] {
        let data = include_str!("../../../../openpilot/selfdrive/carrot_settings.json");
        let catalog = Catalog::from_data(Value::parse(data).unwrap()).unwrap();
        let shown = catalog.for_vehicle(vehicle).unwrap();
        let mut lists = [Vec::new(), Vec::new(), Vec::new()];
        let mut names = Vec::new();
        for (_, items) in fields(&shown.groups).unwrap() {
            for item in array(items).unwrap() {
                let parent = item.get("detail_parent");
                // One level, inside the parent's group, below a shown parent.
                assert!(
                    !parent.truth()
                        || array(items).unwrap().iter().any(|other| {
                            other.get("name") == parent && !other.get("detail_parent").truth()
                        }),
                    "{item:?}"
                );
                lists[usize::from(parent.truth())].push(item.get("name").string().unwrap());
                names.push(item.get("name").clone());
            }
        }
        let hidden = array(&shown.hidden).unwrap();
        lists[2] = hidden
            .iter()
            .map(|i| i.get("name").string().unwrap())
            .collect();
        assert_eq!(
            names.len() + hidden.len(),
            array(catalog.data.get("params")).unwrap().len()
        );
        // The menu lists the same names, and a child in the group of its parent.
        let mut listed = 0;
        for category in array(&shown.categories).unwrap() {
            for group in array(category.get("groups")).unwrap() {
                let items: Vec<_> = array(group.get("sections"))
                    .unwrap()
                    .iter()
                    .flat_map(|section| array(section.get("items")).unwrap())
                    .collect();
                for name in &items {
                    let parent = shown
                        .by_name
                        .get(&name.string().unwrap())
                        .get("detail_parent");
                    assert!(names.contains(name) && (!parent.truth() || items.contains(&parent)));
                }
                listed += items.len();
            }
        }
        assert_eq!(listed, names.len());
        lists
    }

    fn known(brand: &str, facts: &[&str]) -> Vehicle {
        Vehicle {
            brand: brand.into(),
            device: "mici".into(),
            facts: Some(facts.iter().chain([&brand]).map(|s| (*s).into()).collect()),
            ..Default::default()
        }
    }

    #[test]
    fn the_menu_shows_what_the_car_uses() {
        let has = |list: &[String], names: &[&str]| {
            names
                .iter()
                .all(|name| list.iter().any(|item| item == name))
        };
        // IONIQ 5 PE: CAN-FD, angle steering, openpilot longitudinal.
        let [first, folded, hidden] = shipped(&known("hyundai", &["canfd", "angle", "long"]));
        assert!(first.len() <= 95, "{} {first:?}", first.len());
        assert!(has(
            &first,
            &[
                "ClusterHud",
                "ObdBleDongle",
                "CarrotCruiseMode",
                "PaddleMode"
            ]
        ));
        assert!(has(&folded, &["RadarTrackFlip", "TFollowDecelBoost"]));
        assert!(has(
            &hidden,
            &[
                "CustomSteerMax",
                "SpeedFromPCM",
                "TeslaAutoSpeedLimit",
                "ClassicCgwBlinker",
                "LongTuningKpV",
                "CruiseButtonTest1",
                "ShowTpms",
                "ShowDebugUI"
            ]
        ));

        // A torque-steering Hyundai on classic CAN with its own ACC.
        let [first, folded, hidden] = shipped(&known("hyundai", &["pcm"]));
        assert!(has(
            &first,
            &[
                "CustomSteerMax",
                "LateralTorqueCustom",
                "SpeedFromPCM",
                "ClassicCgwBlinker"
            ]
        ));
        assert!(has(
            &hidden,
            &[
                "CanfdHDA2",
                "VehicleNaviCanControl",
                "TFollowGap1",
                "PaddleMode"
            ]
        ));
        // Its auto-resume waits for the planner.
        assert!(has(
            &first,
            &["StopDistanceCarrot", "MyDrivingMode", "StopGoLongAssist"]
        ));
        assert!(has(
            &folded,
            &[
                "AChangeCostStarting",
                "StopGoStopStrength",
                "StopGoStartStrength"
            ]
        ));

        // SpeedFromPCM 0 or 3: its cruise buttons follow the planner's speed.
        let [first, folded, hidden] = shipped(&known("hyundai", &["pcm", "plan"]));
        let used = [first, folded].concat();
        assert!(has(
            &used,
            &[
                "TFollowGap4",
                "CruiseMaxVals0",
                "LeadAccelResponseTF4",
                "TrafficStopGap",
                "StopGoLongAssist",
                "CruiseButtonTest1"
            ]
        ));
        assert!(has(&hidden, &["LongTuningKpV", "StoppingAccel"]));

        // Tesla: a parent that goes leaves the children this car uses.
        let [first, _, hidden] = shipped(&known("tesla", &["angle", "long"]));
        assert!(has(
            &first,
            &[
                "TeslaAutoSpeedLimit",
                "LaneChangeLeverWait",
                "RadarTrackFlip",
                "AutoGasTokSpeed",
                "LongTuningKpV"
            ]
        ));
        assert!(has(
            &hidden,
            &[
                "EnableRadarTracks",
                "AutoCruiseControl",
                "CanfdBlinkerKick",
                "HyundaiCameraSCC"
            ]
        ));

        // A value left over from another car that still acts can be put back.
        let mut toyota = known("toyota", &["long", "pcm"]);
        assert!(has(
            &shipped(&toyota)[2],
            &["CanfdBlinkerKick", "HardwareC3xLite", "LongTuningKpV"]
        ));
        toyota.changed = vec!["CanfdBlinkerKick".into(), "HardwareC3xLite".into()];
        let [first, ..] = shipped(&toyota);
        assert!(has(
            &first,
            &["CanfdBlinkerKick", "HardwareC3xLite", "LongActuatorDelay"]
        ));

        // Car not known yet, C3: everything for a car, and what this screen draws.
        let c3 = Vehicle {
            device: "tizi".into(),
            ..Default::default()
        };
        let [_, _, hidden] = shipped(&c3);
        assert_eq!(
            hidden,
            [
                "DmPreviewAlways",
                "ShowDebugUI",
                "ScreenOn",
                "ShowModelView"
            ]
        );

        // The new web draws the C3 screen on a C4 too.
        let mut c4 = known("hyundai", &["canfd", "angle", "long"]);
        c4.new_web = true;
        assert!(!shipped(&c4)[2]
            .iter()
            .any(|name| name == "ShowTpms" || name == "ShowRadarInfo"));
    }

    #[test]
    fn car_facts_come_from_car_params() {
        let bytes = |set: &dyn Fn(openpilot_cereal::car_capnp::car_params::Builder<'_>)| {
            let mut message = capnp::message::Builder::new_default();
            let mut cp =
                message.init_root::<openpilot_cereal::car_capnp::car_params::Builder<'_>>();
            cp.set_brand("hyundai");
            cp.set_car_fingerprint("HYUNDAI_IONIQ_5_PE");
            cp.set_flags(CANFD | CANFD_HDA2);
            set(cp);
            capnp::serialize::write_message_to_words(&message)
        };
        let car = |set: &dyn Fn(openpilot_cereal::car_capnp::car_params::Builder<'_>)| {
            facts(&bytes(set), 2)
        };
        let angle = openpilot_cereal::car_capnp::car_params::SteerControlType::Angle;
        assert_eq!(
            car(&|mut cp| {
                cp.set_steer_control_type(angle);
                cp.set_openpilot_longitudinal_control(true);
            })
            .unwrap(),
            ["canfd", "angle", "long", "HYUNDAI_IONIQ_5_PE", "hyundai"]
        );
        assert_eq!(
            car(&|mut cp| {
                cp.set_flags(0);
                cp.set_pcm_cruise(true);
                cp.set_min_steer_speed(8.);
            })
            .unwrap(),
            ["pcm", "min_steer", "HYUNDAI_IONIQ_5_PE", "hyundai"]
        );
        // Which SpeedFromPCM lets the planner's speed reach which car's buttons.
        for (brand, long, modes) in [
            ("hyundai", false, vec![0, 3]),
            ("mazda", false, vec![0, 3]),
            ("hyundai", true, vec![]),
            ("toyota", false, vec![]),
        ] {
            let bytes = bytes(&|mut cp| {
                cp.set_brand(brand);
                cp.set_pcm_cruise(true);
                cp.set_openpilot_longitudinal_control(long);
            });
            let plan = |mode: &i64| facts(&bytes, *mode).unwrap().contains(&"plan".into());
            let found: Vec<i64> = (0..4).filter(plan).collect();
            assert_eq!(found, modes, "{brand} {long}");
        }
        // Not driving this car: the menu keeps everything.
        assert_eq!(car(&|mut cp| cp.set_dashcam_only(true)), None);
        assert_eq!(car(&|mut cp| cp.set_passive(true)), None);
        assert_eq!(car(&|mut cp| cp.set_brand("mock")), None);
        assert_eq!(facts(b"garbage", 0), None);
    }
}
