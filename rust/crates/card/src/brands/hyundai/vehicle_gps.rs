//! Receive-only vehicle-position continuity; not an OEM satellite-fix flag.
use openpilot_can::dbc::Dbc;
use openpilot_cereal::car_capnp::car_state;
const TIMEOUT: f64 = 2.5;
pub const MESSAGE: &str = "VEHICLE_POSITION_374";
/// joongyu01 vehicle_gps.py: CAN-FD position with signed coordinates and its own heading.
pub const CANFD_MESSAGE: &str = "CANFD_VEHICLE_POSITION_206";
/// GENESIS_GV80_PE overlay DBC: a 10 Hz position with its heading in a message of its own.
pub const HIGH_RATE_MESSAGE: &str = "VEHICLE_POSITION_2D2";
pub const HIGH_RATE_HEADING_MESSAGE: &str = "VEHICLE_HEADING_2D3";
const CANFD_COORD_SCALE: f64 = 180.0 / 2_147_483_648.0;
const CANFD_HEADING_SCALE: f64 = 360.0 / 65536.0;

pub fn supported(dbc: &Dbc) -> bool {
    let Ok(message) = dbc.message(MESSAGE) else {
        return false;
    };
    message.address == 0x374
        && message.size == 8
        && [("LATITUDE", 0), ("LONGITUDE", 32)]
            .iter()
            .all(|(name, bit)| {
                message.signals.iter().any(|s| {
                    s.name == *name
                        && s.start_bit == *bit
                        && s.size == 32
                        && s.little_endian
                        && !s.signed
                        && s.factor == 1e-6
                        && s.offset == 0.
                })
            })
}

fn close(value: f64, expected: f64) -> bool {
    (value - expected).abs() <= expected.abs() * 1e-9
}

/// 0x206 checked by layout (signed 32-bit coordinates, 16-bit heading), not by vehicle.
pub fn supported_canfd(dbc: &Dbc) -> bool {
    let Ok(message) = dbc.message(CANFD_MESSAGE) else {
        return false;
    };
    let field = |name: &str, bit: usize, size: usize, signed: bool, factor: f64| {
        message.signals.iter().any(|s| {
            s.name == name
                && s.start_bit == bit
                && s.size == size
                && s.little_endian
                && s.signed == signed
                && close(s.factor, factor)
                && s.offset == 0.
        })
    };
    message.address == 0x206
        && message.size == 32
        && field("LATITUDE", 128, 32, true, CANFD_COORD_SCALE)
        && field("LONGITUDE", 160, 32, true, CANFD_COORD_SCALE)
        && field("HEADING", 192, 16, false, CANFD_HEADING_SCALE)
}

/// 0x2D2 checked by layout, like 0x206.
pub fn supported_high_rate(dbc: &Dbc) -> bool {
    let Ok(message) = dbc.message(HIGH_RATE_MESSAGE) else {
        return false;
    };
    message.address == 0x2D2
        && message.size == 8
        && [("LATITUDE", 0), ("LONGITUDE", 32)]
            .iter()
            .all(|(name, bit)| {
                message.signals.iter().any(|s| {
                    s.name == *name
                        && s.start_bit == *bit
                        && s.size == 32
                        && s.little_endian
                        && s.signed
                        && close(s.factor, CANFD_COORD_SCALE)
                        && s.offset == 0.
                })
            })
}

/// The position messages, first fresh one wins.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Layout {
    HighRate,
    Legacy,
    Canfd,
}
const LAYOUTS: [Layout; 3] = [Layout::HighRate, Layout::Legacy, Layout::Canfd];

fn native_heading(raw: [u8; 2]) -> Option<f64> {
    let heading = u16::from_le_bytes(raw);
    (heading != 0xFFFF).then(|| (f64::from(heading) * CANFD_HEADING_SCALE).rem_euclid(360.))
}

/// (point, native heading) of one frame; None for a wrong layout or invalid position. The
/// heading of 0x2D2 is not in its frame.
fn decode(layout: Layout, raw: &[u8]) -> Option<([f64; 2], Option<f64>)> {
    if layout == Layout::Legacy {
        // Positive northern/eastern coordinates are the only validated 0x374 encoding.
        let bytes: [u8; 8] = raw.try_into().ok()?;
        let point = [
            f64::from(u32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]])) / 1e6,
            f64::from(u32::from_le_bytes([bytes[4], bytes[5], bytes[6], bytes[7]])) / 1e6,
        ];
        let valid = point[0] > 0. && point[0] <= 85.05112878 && point[1] > 0. && point[1] <= 180.;
        return valid.then_some((point, None));
    }
    let high_rate = layout == Layout::HighRate;
    if raw.len() != if high_rate { 8 } else { 32 } {
        return None;
    }
    let position = if high_rate { raw } else { &raw[16..24] };
    let lat = i32::from_le_bytes([position[0], position[1], position[2], position[3]]);
    let lon = i32::from_le_bytes([position[4], position[5], position[6], position[7]]);
    if [lat, lon]
        .iter()
        .any(|v| [-1, i32::MAX, i32::MIN].contains(v))
    {
        return None;
    }
    let point = [
        f64::from(lat) * CANFD_COORD_SCALE,
        f64::from(lon) * CANFD_COORD_SCALE,
    ];
    if point[0].abs() > 85.05112878
        || point[1].abs() > 180.
        || (point[0].abs() < 1e-4 && point[1].abs() < 1e-4)
    {
        return None;
    }
    let native = if high_rate {
        None
    } else {
        native_heading([raw[24], raw[25]])
    };
    Some((point, native))
}

/// The newest frame of one position message: (receipt ns, raw bytes).
pub struct Source<'a> {
    pub stamp: u64,
    pub raw: &'a [u8],
}
#[derive(Debug, Default)]
pub struct Fix {
    pub available: bool,
    pub valid: bool,
    pub latitude: f64,
    pub longitude: f64,
    pub sample_mono_time: u64,
    pub heading_deg: f64,
    pub heading_valid: bool,
}
impl Fix {
    pub fn write(&self, mut out: car_state::vehicle_gps::Builder<'_>) {
        out.set_available(self.available);
        out.set_valid(self.valid);
        out.set_latitude(self.latitude);
        out.set_longitude(self.longitude);
        out.set_sample_mono_time(self.sample_mono_time);
        out.set_heading_deg(self.heading_deg as f32);
        out.set_heading_valid(self.heading_valid);
    }
}
#[derive(Default)]
pub struct VehicleGps {
    stamp: u64,
    tick: u64,
    heading_stamp: u64,
    point: Option<[f64; 2]>,
    runs: u8,
    travel: f64,
    frozen_travel: f64,
    heading: f64,
    accepted: bool,
    frozen: bool,
    /// The position message tracked now.
    active: Option<Layout>,
}
fn age(now: u64, then: u64) -> f64 {
    (now as i128 - then as i128) as f64 / 1e9
}
fn displacement(a: [f64; 2], b: [f64; 2]) -> (f64, f64) {
    let dy = (b[0] - a[0]).to_radians() * 6_371_000.;
    let dx = (b[1] - a[1]).to_radians() * 6_371_000. * ((a[0] + b[0]) / 2.).to_radians().cos();
    (dx.hypot(dy), dx.atan2(dy).to_degrees().rem_euclid(360.))
}
impl VehicleGps {
    fn reset_tracking(&mut self) {
        let tick = self.tick;
        *self = Self {
            tick,
            ..Self::default()
        };
    }

    /// `sources`: 0x2D2, 0x374 and 0x206, None when the DBC lacks that layout. The first
    /// fresh one wins; switching message restarts the continuity check. `heading`: 0x2D3,
    /// the heading of 0x2D2.
    pub fn update(
        &mut self,
        now: u64,
        sources: [Option<Source<'_>>; 3],
        heading: Source<'_>,
        bus_timeout: bool,
        speed: f64,
        reverse: bool,
    ) -> Fix {
        let dt = if self.tick > 0 {
            age(now, self.tick)
        } else {
            0.
        };
        self.tick = now;
        let speed_ok = speed.is_finite() && (0. ..=90.).contains(&speed);
        if !(0. ..=TIMEOUT).contains(&dt) || !speed_ok {
            self.runs = 0;
            self.accepted = false;
        }
        if speed_ok && (0. ..=TIMEOUT).contains(&dt) {
            self.travel += speed * dt;
            self.frozen_travel += speed * dt;
        }
        let is_fresh = |source: &Option<Source<'_>>| {
            source.as_ref().is_some_and(|s| {
                s.stamp > 0 && (0. ..=TIMEOUT).contains(&age(now, s.stamp)) && !bus_timeout
            })
        };
        let chosen = sources.iter().position(is_fresh);
        let fresh = chosen.is_some();
        let index = chosen
            .or_else(|| LAYOUTS.iter().position(|l| Some(*l) == self.active))
            .or_else(|| sources.iter().position(Option::is_some))
            .unwrap_or(1);
        let layout = LAYOUTS[index];
        let (stamp, raw) = sources[index]
            .as_ref()
            .map_or((0, &[][..]), |s| (s.stamp, s.raw));
        let min_elapsed = if layout == Layout::Legacy { 0.5 } else { 0.05 };
        if self.active != Some(layout) {
            self.reset_tracking();
            self.active = Some(layout);
        }
        if stamp != self.stamp {
            let elapsed = age(stamp, self.stamp);
            self.stamp = stamp;
            let mut decoded = decode(layout, raw);
            let mut heading_at = stamp;
            if layout == Layout::HighRate {
                heading_at = heading.stamp;
                let native = <[u8; 8]>::try_from(heading.raw)
                    .ok()
                    .filter(|_| {
                        heading.stamp > 0 && (0. ..=TIMEOUT).contains(&age(now, heading.stamp))
                    })
                    .and_then(|raw| native_heading([raw[0], raw[1]]));
                if let Some(point) = &mut decoded {
                    point.1 = native;
                }
            }
            let (distance, course) = match (decoded, self.point) {
                (Some((point, _)), Some(old)) => displacement(old, point),
                _ => (0., 0.),
            };
            let consistent = self.point.is_some()
                && (min_elapsed..=TIMEOUT).contains(&elapsed)
                && distance <= (90. * elapsed).min(15. + 2. * self.travel);
            if let Some((point, native)) = decoded.filter(|_| fresh && speed_ok) {
                self.runs = if consistent {
                    (self.runs + 1).min(3)
                } else {
                    1
                };
                if self.point != Some(point) {
                    self.frozen_travel = 0.;
                }
                // Only a newly repeated coordinate proves a freeze.
                self.frozen = self.frozen_travel > 15.;
                if let Some(native) = native.filter(|_| !reverse) {
                    if consistent && self.runs >= 3 {
                        self.heading = native;
                        self.heading_stamp = heading_at;
                    } else if !consistent {
                        self.heading_stamp = 0;
                    }
                } else if consistent && self.runs >= 3 && distance >= 5. && speed >= 2. && !reverse
                {
                    self.heading = course;
                    self.heading_stamp = stamp;
                } else if !consistent {
                    self.heading_stamp = 0;
                }
                self.point = Some(point);
                self.accepted = self.runs >= 3;
            } else {
                self.point = None;
                self.runs = 0;
                self.heading_stamp = 0;
                self.accepted = false;
            }
            self.travel = 0.;
        }
        let valid = fresh && self.accepted && speed_ok && !self.frozen;
        if !fresh {
            self.runs = 0;
            self.accepted = false;
            self.heading_stamp = 0;
        }
        let heading_valid = valid
            && !reverse
            && self.heading_stamp > 0
            && (0. ..=if speed < 0.5 { 30. } else { TIMEOUT })
                .contains(&age(now, self.heading_stamp));
        let point = self.point.unwrap_or([0., 0.]);
        Fix {
            available: self.stamp > 0,
            valid,
            latitude: point[0],
            longitude: point[1],
            sample_mono_time: self.stamp,
            heading_deg: self.heading,
            heading_valid,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    const NO_HEADING: Source<'static> = Source { stamp: 0, raw: &[] };
    #[test]
    fn dbc_profile_is_verified_by_layout_and_not_vehicle_name() {
        let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc");
        let source = std::fs::read_to_string(path).unwrap();
        assert!(supported(&Dbc::parse("any-car", &source).unwrap()));
        for source in [
            source.replace(
                "BO_ 884 VEHICLE_POSITION_374: 8",
                "BO_ 885 VEHICLE_POSITION_374: 8",
            ),
            source.replace(
                "SG_ LATITUDE : 0|32@1+ (0.000001,0)",
                "SG_ LATITUDE : 0|32@1- (0.000001,0)",
            ),
        ] {
            assert!(!supported(
                &Dbc::parse("HYUNDAI IONIQ 5 PE", &source).unwrap()
            ));
        }
    }
    fn legacy(
        gps: &mut VehicleGps,
        (now, stamp): (u64, u64),
        raw: &[u8],
        speed: f64,
        (reverse, timeout): (bool, bool),
    ) -> Fix {
        gps.update(
            now,
            [None, Some(Source { stamp, raw }), None],
            NO_HEADING,
            timeout,
            speed,
            reverse,
        )
    }
    fn bytes(lat: f64, lon: f64) -> Vec<u8> {
        [(lat * 1e6).round() as u32, (lon * 1e6).round() as u32]
            .into_iter()
            .flat_map(u32::to_le_bytes)
            .collect()
    }
    #[test]
    fn requires_three_consistent_samples_and_rejects_stale_and_frozen_positions() {
        let mut gps = VehicleGps::default();
        for second in 1..=3 {
            let fix = legacy(
                &mut gps,
                (second * 1_000_000_000, second * 1_000_000_000),
                &bytes(37. + second as f64 * 0.0001, 127.),
                10.,
                (false, false),
            );
            assert_eq!(fix.valid, second == 3);
            assert_eq!(fix.heading_valid, second == 3);
        }
        let last = bytes(37.0003, 127.);
        for times in [
            (6_000_000_001, 3_000_000_000),
            (7_000_000_000, 7_000_000_000),
            (8_000_000_000, 8_000_000_000),
        ] {
            assert!(!legacy(&mut gps, times, &last, 10., (false, false)).valid);
        }
    }
    #[test]
    fn highway_motion_between_samples_is_not_a_frozen_coordinate() {
        let mut gps = VehicleGps::default();
        for second in 1..=4 {
            let fix = legacy(
                &mut gps,
                (second * 1_000_000_000, second * 1_000_000_000),
                &bytes(37. + second as f64 * 0.0003, 127.),
                33.,
                (false, false),
            );
            assert_eq!(fix.valid, second >= 3);
        }
        let fix = legacy(
            &mut gps,
            (5_000_000_000, 5_000_000_000),
            &bytes(37.0015, 127.),
            33.,
            (true, false),
        );
        assert!(fix.valid);
        assert!(!fix.heading_valid);
    }
    #[test]
    fn invalid_speed_raw_length_jump_or_bus_timeout_cannot_produce_a_fix() {
        for (raw, speed, timeout) in [
            (bytes(37., 127.), f64::NAN, false),
            (vec![0; 7], 0., false),
            (bytes(37., 127.), 0., true),
            (bytes(0., 127.), 0., false),
        ] {
            let fix = legacy(
                &mut VehicleGps::default(),
                (1_000_000_000, 1_000_000_000),
                &raw,
                speed,
                (false, timeout),
            );
            assert!(!fix.valid);
        }
    }
    fn canfd_bytes(lat: f64, lon: f64, heading: u16) -> Vec<u8> {
        let mut raw = vec![0; 32];
        raw[16..20].copy_from_slice(&((lat / CANFD_COORD_SCALE).round() as i32).to_le_bytes());
        raw[20..24].copy_from_slice(&((lon / CANFD_COORD_SCALE).round() as i32).to_le_bytes());
        raw[24..26].copy_from_slice(&heading.to_le_bytes());
        raw
    }
    #[test]
    fn canfd_layout_is_checked_on_the_dbc() {
        let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc");
        let source = std::fs::read_to_string(path).unwrap();
        assert!(supported_canfd(&Dbc::parse("any-car", &source).unwrap()));
        let unsigned = source.replace(
            "SG_ LATITUDE : 128|32@1- (8.381903171539307e-08,0)",
            "SG_ LATITUDE : 128|32@1+ (8.381903171539307e-08,0)",
        );
        assert!(!supported_canfd(&Dbc::parse("any-car", &unsigned).unwrap()));
    }
    // joongyu01 vehicle_gps.py: 0x206 signed coordinates and its own heading.
    #[test]
    fn canfd_position_uses_signed_coordinates_and_its_own_heading() {
        let mut gps = VehicleGps::default();
        let east = (90. / CANFD_HEADING_SCALE) as u16;
        let mut fix = Fix::default();
        for step in 1..=3u64 {
            let now = step * 100_000_000;
            let raw = canfd_bytes(-33.8 - step as f64 * 1e-5, 151.2, east);
            fix = gps.update(
                now,
                [
                    None,
                    None,
                    Some(Source {
                        stamp: now,
                        raw: &raw,
                    }),
                ],
                NO_HEADING,
                false,
                10.,
                false,
            );
        }
        assert!(fix.valid && fix.heading_valid);
        assert!((fix.heading_deg - 90.).abs() < 1e-9);
        assert!(fix.latitude < -33.8);
        let mut sentinel = canfd_bytes(37., 127., 0);
        sentinel[16..20].copy_from_slice(&i32::MAX.to_le_bytes());
        for raw in [canfd_bytes(0., 0., 0), sentinel, vec![0; 24]] {
            assert!(decode(Layout::Canfd, &raw).is_none());
        }
    }
    #[test]
    fn fresh_0x374_wins_and_a_switch_restarts_the_check() {
        let mut gps = VehicleGps::default();
        let canfd = canfd_bytes(37.5, 127., 0xFFFF);
        for step in 1..=3u64 {
            let now = step * 1_000_000_000;
            let raw = bytes(37. + step as f64 * 0.0001, 127.);
            let fix = gps.update(
                now,
                [
                    None,
                    Some(Source {
                        stamp: now,
                        raw: &raw,
                    }),
                    Some(Source {
                        stamp: now,
                        raw: &canfd,
                    }),
                ],
                NO_HEADING,
                false,
                10.,
                false,
            );
            assert!(fix.latitude < 37.1);
            assert_eq!(fix.valid, step == 3);
        }
        // 0x374 goes stale: 0x206 takes over and must prove continuity again.
        let stale = bytes(37.0003, 127.);
        let fix = gps.update(
            6_000_000_000,
            [
                None,
                Some(Source {
                    stamp: 3_000_000_000,
                    raw: &stale,
                }),
                Some(Source {
                    stamp: 6_000_000_000,
                    raw: &canfd,
                }),
            ],
            NO_HEADING,
            false,
            10.,
            false,
        );
        assert!(!fix.valid);
        assert!((fix.latitude - 37.5).abs() < 1e-6);
    }
}
