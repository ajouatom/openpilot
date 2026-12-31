//! `visible_hda1` settings from joongyu01/carrot-wip-dev
//! server/services/settings.py: an HDA1 CCNC-only setting is listed only on
//! such a car (`Catalog::for_brand`), from CarParamsPersistent.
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
        let (group, menu, count, menu_count) =
            listed(&catalog.for_brand("hyundai", false, true, "tici").unwrap());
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
            let (group, menu, count, menu_count) =
                listed(&catalog.for_brand(brand, false, false, "tici").unwrap());
            assert_eq!(group, ["Plain", "NotOnGm"]);
            assert_eq!(menu, ["Plain", "NotOnGm"]);
            assert!(count.number_eq(2) && menu_count.number_eq(2));
        }

        // The brand rule still applies on its own and together with visible_hda1.
        let (group, ..) = listed(&catalog.for_brand("gm", false, true, "tici").unwrap());
        assert_eq!(group, ["Plain", "Hda1Only"]);
        let (group, menu, count, menu_count) =
            listed(&catalog.for_brand("gm", false, false, "tici").unwrap());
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
            let (group, menu, count, menu_count) =
                listed(&catalog.for_brand("hyundai", false, false, device).unwrap());
            assert_eq!(group, names, "{device}");
            assert_eq!(menu, names, "{device}");
            assert!(
                count.number_eq(names.len() as i64) && menu_count.number_eq(names.len() as i64)
            );
        }
    }
}
