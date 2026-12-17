//! KA4-RUST targets the pre-facelift HDA1 vehicle with stock radar SCC.
//! Connecting at the camera does not turn radar SCC into camera SCC.
pub(super) fn stock(candidate: &str) -> bool {
    candidate == "KIA_CARNIVAL_4TH_GEN"
}

#[cfg(test)]
mod tests {
    use super::super::{flags, parameters::{parameters, ParamsInput}};
    use openpilot_cereal::car_capnp::car_params;
    use openpilot_params::Params;

    #[test]
    fn stock_profile_ignores_saved_conversion_switches_without_rewriting_them() {
        let dir = tempfile::tempdir().unwrap();
        let settings = Params::open(dir.path(), "d").unwrap();
        for key in ["CanfdHDA2", "HyundaiCameraSCC", "EnableRadarTracks"] {
            settings.put(key, b"1").unwrap();
        }
        for key in [
            "CanfdBlinkerControl", "CanfdBlinkerKick", "CanfdBlinkerKickNoLever",
            "CanfdBlinkerKickNoStock", "HyundaiCanfdClusterDirectTx",
        ] {
            settings.put_bool(key, true).unwrap();
        }
        let msg = parameters(ParamsInput {
            candidate: "KIA_CARNIVAL_4TH_GEN",
            fingerprints: &[(0, vec![(0x1cf, 8), (0x130, 16)]), (2, vec![])],
            firmware: &[],
            alpha_long: true,
            is_release: false,
            settings: &settings,
        }).unwrap();
        let cp = msg.get_root_as_reader::<car_params::Reader<'_>>().unwrap();
        assert!(cp.get_pcm_cruise());
        assert!(!cp.get_alpha_longitudinal_available());
        assert!(!cp.get_openpilot_longitudinal_control());
        assert_ne!(cp.get_flags() & flags::RADAR_SCC, 0);
        assert_eq!(cp.get_flags() & (flags::CAMERA_SCC | flags::HDA2 | flags::CLUSTER_DIRECT_TX), 0);
        for cfg in cp.get_safety_configs().unwrap().iter() {
            let blocked = flags::safety::LONG | flags::safety::CANFD_BLINKER_KICK
                | flags::safety::CANFD_SPAS_BLINKERS | flags::safety::CLUSTER_DIRECT_TX;
            assert_eq!(cfg.get_safety_param() & blocked, 0);
        }
        assert!(settings.get_bool("CanfdBlinkerControl").unwrap());
        assert!(settings.get_bool("CanfdHDA2").unwrap());
        assert!(!super::stock("HYUNDAI_TUCSON_4TH_GEN"));
        assert!(!super::stock("KIA_CARNIVAL_4TH_GEN_HEV"));
    }
}
