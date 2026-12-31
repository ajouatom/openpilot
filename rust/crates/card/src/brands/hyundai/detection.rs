//! Native translation of Hyundai `_get_params` capability and safety detection.
use super::{
    bus::{contains, size, CanBus, Fingerprints},
    flags::{self as f, ext, safety},
};
use openpilot_cereal::car_capnp::car_params::SafetyModel;

pub struct DetectionInput<'a> {
    pub candidate: &'a str,
    pub fingerprints: &'a Fingerprints,
    pub flags: u32,
    pub has_radar_dbc: bool,
    pub camera_scc: i32,
    pub hda2: i32,
    pub radar_tracks: i32,
    pub alpha_long: bool,
}

#[derive(Debug)]
pub struct Detection {
    pub flags: u32,
    pub ext_flags: u32,
    pub bsm: bool,
    pub radar_unavailable: bool,
    pub longitudinal: bool,
    pub safety_model: SafetyModel,
    pub safety_param: u16,
    pub bus: CanBus,
}

pub fn bosch_mrrevo14f_bus(
    candidate: &str,
    flags: u32,
    fingerprints: &Fingerprints,
    buses: &[u8],
) -> Option<u8> {
    if flags & f::CANFD != 0
        || !matches!(
            candidate,
            "HYUNDAI_ELANTRA"
                | "HYUNDAI_ELANTRA_GT_I30"
                | "HYUNDAI_KONA"
                | "HYUNDAI_KONA_EV"
                | "HYUNDAI_KONA_EV_2022"
                | "KIA_FORTE"
        )
    {
        return None;
    }
    buses
        .iter()
        .copied()
        .find(|bus| (0x601..0x613).all(|address| size(fingerprints, *bus, address) == Some(8)))
}

pub fn detect(input: DetectionInput<'_>) -> Detection {
    let DetectionInput {
        candidate,
        fingerprints: fp,
        mut flags,
        has_radar_dbc,
        camera_scc,
        hda2,
        radar_tracks,
        alpha_long,
    } = input;
    if camera_scc > 0 {
        flags |= f::CAMERA_SCC;
    } else if hda2 > 0 && flags & f::CANFD != 0 {
        // carrot 3d43de5c: a stock HDA2 harness reads SCC on ECAN; a platform's
        // HDA1 camera-SCC default must not override the selected harness topology.
        flags &= !f::CAMERA_SCC;
    }
    let bus = CanBus::fingerprint(fp, hda2 > 0, camera_scc);
    let mut ext_flags = if candidate == "KIA_SORENTO" {
        ext::RADAR_GROUP4
    } else {
        0
    };
    if let Some(observed) = bosch_mrrevo14f_bus(candidate, flags, fp, &[bus.cam, bus.acan]) {
        ext_flags |= ext::BOSCH_RADAR;
        if observed == bus.acan {
            ext_flags |= ext::BOSCH_RADAR_BUS1;
        }
    }
    let mut safety_param = 0;
    let (bsm, safety_model) = if flags & f::CANFD != 0 {
        if contains(fp, bus.ecan, 0x105) {
            flags |= f::HYBRID;
        }
        if size(fp, bus.ecan, 0xfa) == Some(32) && size(fp, bus.ecan, 0x230) == Some(32) {
            ext_flags |= ext::EV_MODE_230;
        }
        if candidate != "HYUNDAI_TUCSON_4TH_GEN" && contains(fp, bus.cam, 0xcb) {
            flags |= f::ANGLE_CONTROL;
        }
        if contains(fp, bus.acan, 0x210) {
            ext_flags |= ext::RADAR_GROUP1;
        } else if contains(fp, bus.acan, 0x400) && contains(fp, bus.acan, 0x41d) {
            ext_flags |= ext::RADAR_GROUP3;
        }
        if (0x235..0x249).all(|address| size(fp, bus.acan, address) == Some(32)) {
            ext_flags |= ext::CORNER_235;
        }
        if (0x180..0x185).all(|address| size(fp, bus.acan, address) == Some(32)) {
            ext_flags |= ext::CORNER_180;
        }
        if hda2 > 0 {
            flags |= f::HDA2;
            let alt = if camera_scc > 0 {
                contains(fp, bus.acan, 0x110)
            } else {
                contains(fp, bus.cam, 0x110) || !contains(fp, bus.cam, 0x2a4)
            };
            if alt {
                flags |= f::ALT_STEERING;
            }
        }
        // joongyu01 CANFD_1CF_BUTTONS_CAR: the wheel buttons are on 0x1CF; a
        // missing 0x1CF at boot is a fault, not the ALT_BUTTONS variant.
        if !contains(fp, bus.ecan, 0x1cf) && candidate != "HYUNDAI_IONIQ_5_PE" {
            flags |= f::ALT_BUTTONS;
        }
        if contains(fp, bus.ecan, 0x40) {
            flags |= f::ALT_GEARS;
        } else if contains(fp, bus.ecan, 69) {
            ext_flags |= ext::GEARS_69;
        } else if contains(fp, bus.ecan, 112) {
            flags |= f::ALT_GEARS_2;
        } else if !contains(fp, bus.ecan, 0x130) {
            ext_flags |= ext::GEARS_NONE;
        }
        if flags & f::HDA2 != 0 {
            safety_param |= safety::LKA_STEERING;
            if flags & f::ALT_STEERING != 0 {
                safety_param |= safety::ALT_STEERING;
            }
        }
        if flags & f::ALT_BUTTONS != 0 {
            safety_param |= safety::ALT_BUTTONS;
        }
        if flags & f::CAMERA_SCC != 0 {
            safety_param |= safety::CAMERA_SCC;
        }
        if contains(fp, bus.ecan, 0x1fa) {
            ext_flags |= ext::NAVI_CLUSTER;
        }
        // carrot 51058773: rear-corner (0x1BA, 24 B) or front-corner (0x1E5, 16 B) BSD on ECAN or CAM.
        (
            [bus.ecan, bus.cam]
                .iter()
                .any(|&b| size(fp, b, 0x1ba) == Some(24) || size(fp, b, 0x1e5) == Some(16)),
            SafetyModel::HyundaiCanfd,
        )
    } else {
        if contains(fp, 2, 0x485) {
            flags |= f::SEND_LFA;
        }
        if contains(fp, 0, 0x38d) || contains(fp, 2, 0x38d) {
            flags |= f::USE_FCA;
        }
        if flags & f::CAMERA_SCC != 0 {
            safety_param |= safety::CAMERA_SCC;
        }
        if contains(fp, 0, 1348) {
            ext_flags |= ext::NAVI_CLUSTER;
        }
        if contains(fp, 0, 1157) || contains(fp, 2, 1157) {
            ext_flags |= ext::HAS_LFAHDA;
        }
        // CN7 also broadcasts 0x3EF, but its physical cruise switches are on CLU11. One source
        // at startup for both carState and panda, even if 0x3EF arrives late.
        if candidate == "HYUNDAI_ELANTRA_2021" && size(fp, 0, 0x4f1) == Some(4) {
            safety_param |= safety::CLU11_CRUISE_BUTTONS;
        }
        (
            contains(fp, 0, 0x58b),
            if flags & f::LEGACY != 0 {
                SafetyModel::HyundaiLegacy
            } else {
                SafetyModel::Hyundai
            },
        )
    };
    if flags & f::ALT_LIMITS != 0 {
        safety_param |= safety::ALT_LIMITS;
    }
    let mut radar_unavailable = !contains(fp, 1, 0x500) || !has_radar_dbc;
    let mut longitudinal = alpha_long;
    if flags & f::CAMERA_SCC != 0 || radar_tracks > 0 || radar_tracks == -2 {
        radar_unavailable = false;
        longitudinal = camera_scc < 3;
    }
    if longitudinal {
        safety_param |= safety::LONG;
    }
    if flags & f::HYBRID != 0 {
        safety_param |= safety::HYBRID_GAS;
    } else if flags & f::EV != 0 {
        safety_param |= safety::EV_GAS;
    } else if flags & f::FCEV != 0 {
        safety_param |= safety::FCEV_GAS;
    }
    Detection {
        flags,
        ext_flags,
        bsm,
        radar_unavailable,
        longitudinal,
        safety_model,
        safety_param,
        bus,
    }
}

#[cfg(test)]
mod tests {
    use super::{detect, f, safety, DetectionInput, Fingerprints};

    fn run(flags: u32, camera_scc: i32, hda2: i32) -> u32 {
        let fingerprints: &Fingerprints = &[];
        detect(DetectionInput {
            candidate: "KIA_EV9",
            fingerprints,
            flags,
            has_radar_dbc: false,
            camera_scc,
            hda2,
            radar_tracks: 0,
            alpha_long: false,
        })
        .flags
    }

    #[test]
    fn selected_hda2_harness_drops_a_platform_camera_scc_default() {
        // carrot 3d43de5c
        let platform = f::CANFD | f::CAMERA_SCC;
        assert_eq!(run(platform, 0, 1) & f::CAMERA_SCC, 0);
        assert_ne!(run(platform, 0, 0) & f::CAMERA_SCC, 0);
        assert_ne!(run(f::CANFD, 1, 1) & f::CAMERA_SCC, 0);
        // not CAN-FD: unchanged
        assert_ne!(run(f::CAMERA_SCC, 0, 1) & f::CAMERA_SCC, 0);
    }

    #[test]
    fn ioniq_5_pe_keeps_0x1cf_buttons_when_the_fingerprint_missed_them() {
        // joongyu01 CANFD_1CF_BUTTONS_CAR, the HDA2 and the non-HDA2 branch
        let none: &Fingerprints = &[];
        let seen: &Fingerprints = &[(0, vec![(0x1cf, 8)])];
        let alt = |candidate, fingerprints, hda2| {
            let found = detect(DetectionInput {
                candidate,
                fingerprints,
                flags: f::CANFD,
                has_radar_dbc: false,
                camera_scc: 1,
                hda2,
                radar_tracks: 0,
                alpha_long: false,
            });
            [
                found.flags & f::ALT_BUTTONS != 0,
                found.safety_param & safety::ALT_BUTTONS != 0,
            ]
        };
        for hda2 in [0, 1] {
            assert_eq!(alt("HYUNDAI_IONIQ_5_PE", none, hda2), [false, false]);
            assert_eq!(alt("KIA_EV9", none, hda2), [true, true]);
            assert_eq!(alt("KIA_EV9", seen, hda2), [false, false]);
        }
    }
}
