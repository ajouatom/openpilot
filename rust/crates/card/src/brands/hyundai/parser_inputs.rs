use super::{config::CarConfig, flags as f, wire::Values, Error};
use openpilot_can::{dbc::Dbc, parser::Parser, Packet};
use std::{collections::BTreeMap, path::Path, sync::Arc};

/// 2027 GV80 PE (carrot-wip da550a805).
pub const GV80_PE: &str = "GENESIS_GV80_PE";
/// GV80 PE ccIC sends the 0x098 ramp layout in an 8-byte 0x4DC frame.
pub const GV80_PE_RAMP: &str = "NEW_MSG_4DC";

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Channel {
    Pt,
    Cam,
    Alt,
}

pub struct Inputs {
    pub diagnostics: super::diagnostics::Diagnostics,
    pub pt: Parser,
    pub cam: Parser,
    pub alt: Option<Parser>,
    /// Comma Pedal sensor parser (`Bus.party`), only on configured cars.
    pub pedal: Option<Parser>,
    /// joongyu01 `Bus.navi`: optional 24-byte stock TBT (0x2A3) receiver on ECAN.
    pub navi_tbt: Option<Parser>,
    pub captures: BTreeMap<&'static str, (Channel, &'static str)>,
    /// Per message: the frame timestamp it was built from and its signal map.
    pub(crate) values_cache:
        std::cell::RefCell<std::collections::HashMap<(u8, u32), (u64, Values)>>,
}

impl Inputs {
    pub fn new(path: &Path, config: &CarConfig, now: u64) -> Result<Self, Error> {
        let mut dbc = Dbc::load(path)?;
        if config.candidate == GV80_PE {
            // carrot-wip da550a805: GV80 PE ccIC replaces the common 32-byte
            // EV4_RX_2D3 and adds its 8-byte navigation frames on this car only.
            // An older installed rust/bin/radarcan-dbc may not have the file
            // yet; the car then runs without the PE-only frames.
            if let Ok(overlay) = Dbc::load(&path.with_file_name("hyundai_canfd_gv80_pe.dbc")) {
                dbc.apply_overlay(overlay);
            }
        }
        let dbc = Arc::new(dbc);
        let fd = config.flags & f::CANFD != 0;
        let mut pt = Parser::new(Arc::clone(&dbc), if fd { config.bus.ecan } else { 0 }, now);
        let mut alt = if fd {
            Some(Parser::new(Arc::clone(&dbc), config.bus.acan, now))
        } else {
            None
        };
        if fd {
            if super::vehicle_gps::supported(&dbc) {
                pt.add(super::vehicle_gps::MESSAGE, Some(f64::NAN), false, now)?;
            }
            if super::vehicle_gps::supported_canfd(&dbc) {
                pt.add(
                    super::vehicle_gps::CANFD_MESSAGE,
                    Some(f64::NAN),
                    false,
                    now,
                )?;
            }
            // PV5 and EV4 carry the same stock-navigation set (PV5 uses 0x099 for curves only).
            let names = if matches!(config.candidate.as_str(), "KIA_PV5" | "KIA_EV4") {
                &[
                    "CANFD_HDA_INFO_364",
                    "CANFD_NAVI_SEGMENT_099",
                    "CANFD_NAVI_PROFILE_093",
                    "CANFD_NAVI_PROSHORT_094",
                    "CANFD_NAVI_RAMP_098",
                    "CANFD_NAVI_STUB_09A",
                ][..]
            } else {
                &[
                    // joongyu01 PR #591: registered from startup so a head unit that
                    // boots after the 123-frame capture still feeds HDA limits and cameras.
                    "HDA_INFO_4A3",
                    "NEW_MSG_4B4",
                    "NEW_MSG_4B9",
                    "NEW_MSG_4BE",
                    // GV80 head units send the PROLONG profile on 0x4B8 (carrot a76e989f).
                    "NEW_MSG_4B8",
                    "NEW_MSG_4BA",
                    "NEW_MSG_4B7",
                    "NEW_MSG_4B0",
                    "NEW_MSG_4BF",
                ][..]
            };
            // Stock-navigation inputs are optional: a DBC without one (an older
            // installed rust/bin/radarcan-dbc) must not stop card. Readers already
            // treat an unregistered message as absent.
            for name in names {
                if dbc.names.contains_key(*name) {
                    pt.add(name, Some(f64::NAN), false, now)?;
                }
            }
            if config.candidate == GV80_PE && dbc.names.contains_key(GV80_PE_RAMP) {
                pt.add(GV80_PE_RAMP, Some(f64::NAN), false, now)?;
            }
            if matches!(config.candidate.as_str(), "KIA_PV5" | GV80_PE) {
                if let Some(parser) = &mut alt {
                    parser.add("CANFD_NAVI_STATUS_380", Some(f64::NAN), false, now)?;
                }
            }
            if config.flags & f::ALT_BUTTONS == 0 {
                pt.add("CRUISE_BUTTONS", Some(50.), false, now)?;
            }
            if config.ext_flags & f::ext::EV_MODE_230 != 0 {
                pt.add("HCU_STATUS_230", Some(f64::NAN), true, now)?;
            }
        } else {
            pt.add("EMS21", Some(f64::NAN), false, now)?;
        }
        let pedal = match super::pedal::configured(&config.candidate, config.flags) {
            Some(profile) => {
                // Register the configured OEM CC input at its actual receive rate.
                pt.add(profile.cruise_ready.0, Some(10.), false, now)?;
                let dbc = Arc::new(Dbc::load(&path.with_file_name("pedal_interceptor.dbc"))?);
                let mut parser = Parser::new(dbc, super::pedal::BUS, now);
                parser.add("GAS_SENSOR", Some(super::pedal::RX_FREQUENCY), false, now)?;
                Some(parser)
            }
            None => None,
        };
        // Optional: a missing DBC leaves TBT unavailable, never stops card.
        let navi_tbt = if fd {
            super::navigation::tbt::receiver(path, config.bus.ecan, now)
        } else {
            None
        };
        Ok(Self {
            diagnostics: super::diagnostics::Diagnostics::default(),
            pt,
            cam: Parser::new(dbc, if fd { config.bus.cam } else { 2 }, now),
            alt,
            pedal,
            navi_tbt,
            captures: BTreeMap::new(),
            values_cache: Default::default(),
        })
    }

    pub fn parser(&self, channel: Channel) -> Result<&Parser, Error> {
        match channel {
            Channel::Pt => Ok(&self.pt),
            Channel::Cam => Ok(&self.cam),
            Channel::Alt => self
                .alt
                .as_ref()
                .ok_or_else(|| Error::Signal("alt CAN parser".into())),
        }
    }

    pub fn parser_mut(&mut self, channel: Channel) -> Result<&mut Parser, Error> {
        match channel {
            Channel::Pt => Ok(&mut self.pt),
            Channel::Cam => Ok(&mut self.cam),
            Channel::Alt => self
                .alt
                .as_mut()
                .ok_or_else(|| Error::Signal("alt CAN parser".into())),
        }
    }

    pub fn update(&mut self, packets: &[Packet]) -> Result<(), Error> {
        self.diagnostics.seen((&self.pt, Channel::Pt), packets)?;
        self.pt.update(packets)?;
        self.diagnostics.retain_warnings(&mut self.pt);
        self.diagnostics.seen((&self.cam, Channel::Cam), packets)?;
        self.cam.update(packets)?;
        self.diagnostics.retain_warnings(&mut self.cam);
        if let Some(alt) = &mut self.alt {
            self.diagnostics.seen((alt, Channel::Alt), packets)?;
            alt.update(packets)?;
            self.diagnostics.retain_warnings(alt);
        }
        if let Some(pedal) = &mut self.pedal {
            pedal.update(packets)?;
        }
        if let Some(tbt) = &mut self.navi_tbt {
            tbt.update(packets)?;
            self.diagnostics.retain_warnings(tbt);
        }
        Ok(())
    }

    pub fn signal(
        &mut self,
        channel: Channel,
        name: &str,
        signal: &str,
        now: u64,
    ) -> Result<f64, Error> {
        Ok(self.parser_mut(channel)?.signal_lazy(name, signal, now)?)
    }

    pub fn all(
        &mut self,
        channel: Channel,
        name: &str,
        signal: &str,
        now: u64,
    ) -> Result<Vec<f64>, Error> {
        let parser = self.parser_mut(channel)?;
        parser.signal_lazy(name, signal, now)?;
        let message = parser.dbc.message(name)?;
        let index = message
            .signals
            .iter()
            .position(|s| s.name == signal)
            .ok_or_else(|| Error::Signal(signal.into()))?;
        parser
            .states
            .get(&message.address)
            .and_then(|state| state.all_values.get(index))
            .cloned()
            .ok_or(Error::Numeric)
    }

    /// Built once per received frame; later calls in the same cycle share the keys.
    pub fn values(&self, channel: Channel, name: &str) -> Result<Values, Error> {
        let parser = self.parser(channel)?;
        let message = parser.dbc.message(name)?;
        let state = parser
            .states
            .get(&message.address)
            .ok_or_else(|| Error::Signal(name.into()))?;
        let stamp = state.timestamps.back().copied().unwrap_or(0);
        let key = (channel as u8, message.address);
        let mut cache = self.values_cache.borrow_mut();
        if let Some((cached, values)) = cache.get_mut(&key) {
            if *cached == stamp {
                return Ok(values.clone());
            }
            // A new frame of the same message: refresh values, keep the shared names.
            for (signal, value) in message.signals.iter().zip(&state.values) {
                if let Some(slot) = values.get_mut(signal.name.as_str()) {
                    *slot = *value;
                }
            }
            *cached = stamp;
            return Ok(values.clone());
        }
        let values: Values = message
            .signals
            .iter()
            .zip(&state.values)
            .map(|(signal, value)| (std::sync::Arc::from(signal.name.as_str()), *value))
            .collect();
        cache.insert(key, (stamp, values.clone()));
        Ok(values)
    }

    /// Receive time (ns) of the frame a capture was last built from; 0 when
    /// unknown (carrot `lane_line_time`: all four lane fields share it).
    pub fn captured_stamp(&self, key: &str) -> u64 {
        let Some((channel, name)) = self.captures.get(key) else {
            return 0;
        };
        let Ok(parser) = self.parser(*channel) else {
            return 0;
        };
        parser
            .dbc
            .names
            .get(*name)
            .and_then(|address| parser.states.get(address))
            .and_then(|state| state.timestamps.back().copied())
            .unwrap_or(0)
    }

    /// The last frame time of `name` on `channel` (0 when never received).
    pub fn stamp(&self, channel: Channel, name: &str) -> u64 {
        let Ok(parser) = self.parser(channel) else {
            return 0;
        };
        parser
            .dbc
            .names
            .get(name)
            .and_then(|address| parser.states.get(address))
            .and_then(|state| state.timestamps.back().copied())
            .unwrap_or(0)
    }

    /// carrot `rear_gap._fresh`: no bus timeout, a frame of the expected size
    /// received within `max_age` ns of `now`.
    pub fn message_fresh(
        &self,
        channel: Channel,
        name: &str,
        size: usize,
        now: u64,
        max_age: u64,
    ) -> bool {
        let Ok(parser) = self.parser(channel) else {
            return false;
        };
        let Some(&address) = parser.dbc.names.get(name) else {
            return false;
        };
        let stamp = parser
            .states
            .get(&address)
            .and_then(|state| state.timestamps.back().copied())
            .unwrap_or(0);
        !parser.bus_timeout()
            && stamp > 0
            && now >= stamp
            && now - stamp <= max_age
            && parser
                .raw
                .get(&address)
                .is_some_and(|data| data.len() == size)
    }

    pub fn captured(&self, key: &str) -> Result<Option<Values>, Error> {
        self.captures
            .get(key)
            .map(|(channel, name)| self.values(*channel, name))
            .transpose()
    }

    pub fn capture(
        &mut self,
        input: (Channel, &'static str, &'static str),
        ignore_counter: bool,
        now: u64,
    ) -> Result<bool, Error> {
        let (channel, name, key) = input;
        let parser = self.parser_mut(channel)?;
        let Some(address) = parser.dbc.names.get(name).copied() else {
            self.diagnostics.prints.push(format!("{name} not in DBC"));
            return Ok(false);
        };
        if parser.seen_addresses.contains(&address) && !parser.states.contains_key(&address) {
            parser.add(name, None, ignore_counter, now)?;
        }
        if parser.states.contains_key(&address) {
            self.captures.insert(key, (channel, name));
            Ok(true)
        } else {
            Ok(false)
        }
    }

    pub fn validity(&mut self) -> [bool; 2] {
        let mut valid = self.pt.can_valid();
        self.diagnostics.retain_warnings(&mut self.pt);
        if valid {
            valid = self.cam.can_valid();
            self.diagnostics.retain_warnings(&mut self.cam);
        }
        if let Some(alt) = &mut self.alt {
            if valid {
                valid = alt.can_valid();
                self.diagnostics.retain_warnings(alt);
            }
        }
        let timeout = self.pt.bus_timeout()
            || self.cam.bus_timeout()
            || self.alt.as_ref().is_some_and(Parser::bus_timeout);
        [valid, timeout]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn canfd(candidate: &str) -> CarConfig {
        CarConfig {
            candidate: candidate.into(),
            flags: f::CANFD,
            ext_flags: 0,
            bsm: true,
            longitudinal: true,
            pcm: false,
            wheel_speed_factor: 1.,
            wheelbase: 2.756,
            steer_ratio: 16.,
            bus: super::super::bus::CanBus {
                ecan: 0,
                acan: 1,
                cam: 2,
            },
            kick: false,
            kick_no_lever: false,
            kick_alt_stalk: false,
            kick_no_stock: false,
            classic_cgw: false,
        }
    }

    /// carrot-wip da550a805: the GV80 PE profile replaces EV4_RX_2D3 and adds
    /// the 8-byte 0x4DC ramp; other cars keep the common DBC.
    #[test]
    fn gv80_pe_overlay_replaces_the_common_messages_on_that_car_only() {
        let path = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc");
        let pe = Inputs::new(&path, &canfd(GV80_PE), 0).unwrap();
        assert!(!pe.pt.dbc.names.contains_key("EV4_RX_2D3"));
        assert_eq!(pe.pt.dbc.names.get("VEHICLE_HEADING_2D3"), Some(&0x2D3));
        assert_eq!(pe.pt.dbc.messages[&0x2D3].size, 8);
        assert!(pe.pt.states.contains_key(&0x4DC));
        assert!(pe.alt.as_ref().unwrap().states.contains_key(&0x380));
        let gv80 = Inputs::new(&path, &canfd("GENESIS_GV80"), 0).unwrap();
        assert!(gv80.pt.dbc.names.contains_key("EV4_RX_2D3"));
        assert!(!gv80.pt.dbc.names.contains_key(GV80_PE_RAMP));
        // A DBC directory without the overlay file still starts card.
        let dir = std::env::temp_dir().join(format!("gv80pe-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        std::fs::copy(&path, dir.join("hyundai_canfd_generated.dbc")).unwrap();
        assert!(Inputs::new(&dir.join("hyundai_canfd_generated.dbc"), &canfd(GV80_PE), 0).is_ok());
        std::fs::remove_dir_all(&dir).unwrap();
    }

    /// Devices run card with the installed rust/bin/radarcan-dbc, which can be
    /// older than the checkout (2026-12-08 Tucson: no NEW_MSG_4B7, card looped).
    #[test]
    fn older_dbc_without_new_stock_navigation_messages_still_starts() {
        let current = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc");
        let source = std::fs::read_to_string(&current).unwrap();
        let dropped = [
            "NEW_MSG_4B7",
            "NEW_MSG_4B0",
            "NEW_MSG_4BF",
            "CANFD_NAVI_PROSHORT_094",
            "CANFD_NAVI_RAMP_098",
            "CANFD_NAVI_STUB_09A",
        ];
        let mut skip = false;
        let mut older = String::new();
        for line in source.lines() {
            let trimmed = line.trim_start();
            if trimmed.starts_with("BO_ ") {
                skip = dropped
                    .iter()
                    .any(|name| trimmed.contains(&format!(" {name}:")));
            } else if !trimmed.starts_with("SG_ ") && !trimmed.is_empty() {
                skip = false;
            }
            if !skip {
                older.push_str(line);
                older.push('\n');
            }
        }
        let directory = tempfile::tempdir().unwrap();
        let path = directory.path().join("hyundai_canfd_generated.dbc");
        std::fs::write(&path, older).unwrap();
        for candidate in ["HYUNDAI_TUCSON_4TH_GEN", "KIA_EV4"] {
            let inputs = Inputs::new(&path, &canfd(candidate), 0).unwrap();
            assert!(!inputs.pt.states.contains_key(&0x4B7), "{candidate}");
        }
        let inputs = Inputs::new(&current, &canfd("HYUNDAI_TUCSON_4TH_GEN"), 0).unwrap();
        assert!(inputs.pt.states.contains_key(&0x4BA));
        assert!(inputs.pt.states.contains_key(&0x4B7));
    }

    #[test]
    fn late_head_unit_hda_info_is_captured_without_being_seen_first() {
        let current = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc");
        let mut inputs = Inputs::new(&current, &canfd("HYUNDAI_IONIQ_5_PE"), 0).unwrap();
        assert!(inputs.pt.states.contains_key(&0x4A3));
        // Frame 123 of the startup monitor: nothing from the head unit yet.
        assert!(inputs
            .capture((Channel::Pt, "HDA_INFO_4A3", "hda_info_4a3"), false, 0)
            .unwrap());
        let empty = inputs.captured("hda_info_4a3").unwrap().unwrap();
        // Its values start at 0 (CountryCode 0 is UTC): only a received frame names the zone.
        let zone = super::super::state_canfd::hda_zone;
        assert_eq!(zone(&inputs, &empty).unwrap(), None);
        let mut packer = openpilot_can::packer::Packer::new(Arc::clone(&inputs.pt.dbc));
        let data = packer
            .pack("HDA_INFO_4A3", &[("CountryCode", 410.)], None)
            .unwrap();
        let frame = openpilot_can::Frame {
            address: 0x4A3,
            bus: 0,
            data,
        };
        inputs
            .update(&[Packet {
                mono_time: 1_000_000_000,
                frames: vec![frame],
            }])
            .unwrap();
        let received = inputs.captured("hda_info_4a3").unwrap().unwrap();
        assert_eq!(zone(&inputs, &received).unwrap(), Some("Asia/Seoul"));
    }

    // joongyu01 test_canfd_tbt_variant / test_common_navi_tbt: checksum and the 24-byte layout.
    #[test]
    fn stock_tbt_receiver_accepts_only_checksummed_frames() {
        let current = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc");
        let mut inputs = Inputs::new(&current, &canfd("HYUNDAI_IONIQ_5_PE"), 0).unwrap();
        let receiver = inputs.navi_tbt.as_ref().expect("receiver");
        let mut packer = openpilot_can::packer::Packer::new(Arc::clone(&receiver.dbc));
        let data = packer
            .pack(
                super::super::navigation::tbt::MESSAGE,
                &[("TBT_DISPLAY_TYPE", 70.), ("TBT_DISTANCE_TURN_POINT", 350.)],
                None,
            )
            .unwrap();
        assert_eq!(data.len(), 24);
        let mut corrupt = data.clone();
        corrupt[12] ^= 1;
        for (mono_time, data) in [(1_000_000_000, data), (1_200_000_000, corrupt)] {
            let frame = openpilot_can::Frame {
                address: 0x2A3,
                bus: 0,
                data,
            };
            inputs
                .update(&[Packet {
                    mono_time,
                    frames: vec![frame],
                }])
                .unwrap();
        }
        let tbt = super::super::navigation::tbt::Tbt::default();
        let read = |inputs: &Inputs| tbt.frame(inputs.navi_tbt.as_ref().unwrap()).expect("frame");
        let last = read(&inputs);
        assert_eq!(last.values["TBT_DISTANCE_TURN_POINT"], 350.);
        assert_eq!(last.values["TBT_DISPLAY_TYPE"], 70.);
        assert_eq!(last.raw.len(), 24);
        assert_eq!((last.timestamp, last.now), (1_000_000_000, 1_200_000_000));
        // The checksum failure goes to the card warnings instead of piling up in the receiver.
        assert!(inputs.navi_tbt.as_ref().unwrap().diagnostics.is_empty());
        assert!(inputs
            .diagnostics
            .warnings
            .iter()
            .any(|warning| warning.contains("0x2a3")));
        // Without a new frame the copied signals are reused; only the parser clock moves.
        inputs
            .update(&[Packet {
                mono_time: 1_300_000_000,
                frames: vec![],
            }])
            .unwrap();
        let last = read(&inputs);
        assert_eq!((last.timestamp, last.now), (1_000_000_000, 1_300_000_000));
        assert_eq!(last.values["TBT_DISTANCE_TURN_POINT"], 350.);
        // The next frame replaces them.
        let data = packer
            .pack(
                super::super::navigation::tbt::MESSAGE,
                &[("TBT_DISPLAY_TYPE", 70.), ("TBT_DISTANCE_TURN_POINT", 340.)],
                None,
            )
            .unwrap();
        let frame = openpilot_can::Frame {
            address: 0x2A3,
            bus: 0,
            data,
        };
        inputs
            .update(&[Packet {
                mono_time: 1_400_000_000,
                frames: vec![frame],
            }])
            .unwrap();
        let last = read(&inputs);
        assert_eq!(
            (last.timestamp, last.values["TBT_DISTANCE_TURN_POINT"]),
            (1_400_000_000, 340.)
        );
    }
}
