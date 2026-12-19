//! joongyu01 carstate.py `_decode_vehicle_navi_tbt` / `_update_vehicle_navi_tbt`: the stock
//! turn-by-turn message (0x2A3, 24-byte HU_CLU_PE_02 variant on ECAN) into Carrot xTurnInfo
//! (1..8, 9 straight, 10 roundabout) and a dead-reckoned distance in metres.
use crate::brands::hyundai::wire::Values;
use openpilot_can::{checksum::Kind, dbc::Dbc, parser::Parser};
use std::{cell::RefCell, path::Path};

pub const MESSAGE: &str = "CANFD_NAVI_TBT_2A3";
const ADDRESS: u32 = 0x2A3;
const SIZE: usize = 24;
const TIMEOUT_NS: u64 = 2_000_000_000;
/// 0x08 compass (no route), 0x09 recalculating, 0x03 arrived, 0x02 off-route.
const INACTIVE_TYPES: [u8; 5] = [0x00, 0x02, 0x03, 0x08, 0x09];
const STOCK_ROUNDABOUT_TYPES: [u8; 2] = [0x60, 0x69];
const ROUNDABOUT_LINK_CLASS: u8 = 6;
const ROUNDABOUT_ENTRY_MAX_M: f64 = 35.0;
const ROUNDABOUT_EXIT_MAX_M: f64 = 60.0;
const ROUNDABOUT_NEW_TURN_JUMP_M: f64 = 20.0;
/// Stock 0x2A3 distances are rounded to the display step: right after a step down to X the
/// true distance is ~X + step/2 (EV4 stock-navi routes, 834 step-downs).
const STOCK_KM_BIAS_M: f64 = 25.0;
const STOCK_100M_BIAS_M: f64 = 50.0;
const STOCK_100M_LAG_S: f64 = 0.6;
const STOCK_100M_MIN_BIAS_M: f64 = 30.0;
const STOCK_10M_BIAS_M: f64 = 4.5;
/// CarPlay TMap sometimes freezes on one value while the car keeps moving.
const CARPLAY_STALE_MIN_M: f64 = 60.0;
const CARPLAY_TRANSITION_DISTANCE_M: f64 = 100.0;
/// A new CarPlay icon can arrive 15-76 ms before its distance.
const CARPLAY_TRANSITION_CONFIRM_NS: u64 = 150_000_000;

/// The optional ECAN receiver (joongyu01 `Bus.navi` parser). Its CHECKSUM is the CAN-FD
/// CRC16 like the 32-byte camera message at the same address.
pub fn receiver(path: &Path, bus: u8, now: u64) -> Option<Parser> {
    let mut dbc = Dbc::load(&path.with_file_name("hyundai_canfd_navi_tbt_24.dbc")).ok()?;
    let message = dbc.messages.get_mut(&ADDRESS)?;
    for signal in &mut message.signals {
        if signal.name == "CHECKSUM" {
            signal.kind = Kind::HyundaiFd;
        }
    }
    let mut parser = Parser::new(std::sync::Arc::new(dbc), bus, now);
    parser.add(MESSAGE, Some(f64::NAN), true, now).ok()?;
    Some(parser)
}

/// The last accepted 0x2A3 of the receiver: (signals, raw bytes, receipt ns, parser now ns).
#[derive(Clone, Debug)]
pub struct Frame {
    pub values: Values,
    pub raw: Vec<u8>,
    pub timestamp: u64,
    pub now: u64,
}

impl Frame {
    /// Signals and bytes are copied out of the parser once per received frame (`cache`, like
    /// `Inputs::values`); only `now` follows the parser every cycle.
    pub fn read(parser: &Parser, cache: &RefCell<Option<Self>>) -> Option<Self> {
        let state = parser.states.get(&ADDRESS)?;
        let timestamp = state.timestamps.back().copied().unwrap_or(0);
        let mut cache = cache.borrow_mut();
        if cache
            .as_ref()
            .is_none_or(|frame| frame.timestamp != timestamp)
        {
            let message = parser.dbc.messages.get(&ADDRESS)?;
            *cache = Some(Self {
                values: message
                    .signals
                    .iter()
                    .zip(&state.values)
                    .map(|(signal, value)| (std::sync::Arc::from(signal.name.as_str()), *value))
                    .collect(),
                raw: parser.raw.get(&ADDRESS).cloned().unwrap_or_default(),
                timestamp,
                now: 0,
            });
        }
        cache.as_ref().map(|frame| Self {
            now: parser.last_update,
            ..frame.clone()
        })
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Decoded {
    pub turn_info: i8,
    pub dist_m: f64,
    pub step_m: f64,
    pub next_dist_m: f64,
    pub display_type: u8,
    pub carplay: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct TbtOutput {
    /// -1 inactive, 1..8 Carrot xTurnInfo, 9 straight, 10 roundabout guidance.
    pub turn_info: i8,
    pub distance: f64,
    pub next_distance: f64,
    pub display_type: u8,
    /// 0 unavailable, 1 explicit TBT, 2 ADASIS receiver.
    pub source: u8,
}

impl Default for TbtOutput {
    fn default() -> Self {
        Self {
            turn_info: -1,
            distance: 0.0,
            next_distance: 0.0,
            display_type: 0,
            source: 0,
        }
    }
}

fn get(values: &Values, key: &str, default: f64) -> i64 {
    values.get(key).copied().unwrap_or(default).trunc() as i64
}

fn controlled_access(link_class: u8) -> bool {
    matches!(link_class, 1..=3)
}

/// joongyu01 `_decode_vehicle_navi_tbt` (fail-closed on unknown display codes).
pub fn decode(values: &Values, link_class: u8) -> Option<Decoded> {
    let display = get(values, "TBT_DISPLAY_TYPE", 0.0);
    let display_type = u8::try_from(display).ok()?;
    let carplay = get(values, "TBT_SIDE_STREET", 0.0) == 0xFFFF;
    let direction = get(values, "TBT_DIRECTION", 0.0);
    let raw_dist = get(values, "TBT_DISTANCE_TURN_POINT", 65535.0);
    let scale = get(values, "TBT_SCALE", 0.0);
    let dec = get(values, "TBT_DIST_DECIMAL", 0.0);
    let next_raw = get(values, "TBT_NEXT_DISTANCE", 65535.0);
    let next_scale = get(values, "TBT_NEXT_SCALE", 15.0);
    let next_dec = get(values, "TBT_NEXT_DIST_DECIMAL", 0.0);
    if INACTIVE_TYPES.contains(&display_type) || raw_dist == 0xFFFF || !matches!(scale, 0 | 1) {
        return None;
    }
    let (dist_m, step_m) = if scale == 1 {
        if dec > 9 {
            return None;
        }
        (raw_dist as f64 * 1000.0 + dec as f64 * 100.0, 100.0)
    } else {
        let step = if carplay {
            5.0
        } else if raw_dist >= 300 {
            100.0
        } else if raw_dist >= 10 {
            10.0
        } else {
            5.0
        };
        (raw_dist as f64, step)
    };
    let next_dist_m = if next_raw == 0xFFFF
        || !matches!(next_scale, 0 | 1)
        || (next_scale == 1 && next_dec > 9)
    {
        0.0
    } else if next_scale == 1 {
        next_raw as f64 * 1000.0 + next_dec as f64 * 100.0
    } else {
        next_raw as f64
    };
    let access = controlled_access(link_class);
    let turn_info = match display_type {
        0x46 => 1,
        0x47 => {
            if access {
                3
            } else {
                1
            }
        }
        _ if !carplay && STOCK_ROUNDABOUT_TYPES.contains(&display_type) => 10,
        // TMap roundabout: right bypass, left exit or traverse.
        0x44 | 0x45 | 0x66 if carplay => 10,
        // 0x63: compound right-then-left (000003a8 seg7).
        0x43 | 0x63 => 2,
        // Overpass right side-road exit (0x51 far -> 0x2C direction 0x0C close).
        0x51 => {
            if access {
                4
            } else {
                2
            }
        }
        0x2C if direction == 0x0C => {
            if access {
                4
            } else {
                2
            }
        }
        // CarPlay straight continuation vs stock highway fork left.
        0x41 => {
            if carplay {
                9
            } else {
                3
            }
        }
        // Highway fork right; CarPlay surface roads use it for a slight right.
        0x42 => {
            if carplay && !access {
                2
            } else {
                4
            }
        }
        0x93 | 0x95 | 0xA1 | 0xA4 | 0x11 => 4,
        // Close-range branch graphic, direction in 7.5 degree steps clockwise.
        0x0D => match direction {
            0x00 => 3,
            0x20..=0x2F => {
                if access {
                    3
                } else {
                    1
                }
            }
            0x03 => 4,
            _ => 9,
        },
        0xB2 | 0x30 => 6,
        // On a freeway/IC/JC link a 0x48 is a loop connector, never a stop-and-turn U-turn.
        0x48 => {
            if access {
                9
            } else {
                7
            }
        }
        0x70 | 0x72 => 8,
        0x2C | 0x2E | 0x4C | 0x54 | 0x58 | 0x5B | 0x73 | 0x77 | 0xB7 => 9,
        _ => return None,
    };
    Some(Decoded {
        turn_info,
        dist_m,
        step_m,
        next_dist_m,
        display_type,
        carplay,
    })
}

/// Expected true-minus-displayed distance right after a stock 0x2A3 value steps down.
pub fn stock_bias(raw_dist: f64, v_ego: f64) -> f64 {
    if raw_dist >= 1000.0 {
        STOCK_KM_BIAS_M
    } else if raw_dist >= 300.0 {
        STOCK_100M_MIN_BIAS_M.max(STOCK_100M_BIAS_M - STOCK_100M_LAG_S * v_ego.max(0.0))
    } else if raw_dist >= 10.0 {
        STOCK_10M_BIAS_M
    } else {
        0.0
    }
}

/// (turn info, display type, rounded distance, CarPlay).
pub type AnchorKey = (i8, u8, i64, bool);

#[derive(Debug, Default)]
pub struct Tbt {
    pub anchor_key: Option<AnchorKey>,
    pub anchor_dist: f64,
    pub anchor_odom: f64,
    carplay_key: Option<(i64, i64)>,
    carplay_timestamp: u64,
    carplay_confirm_after: u64,
    /// The receiver's last frame, read again only when a new one arrives.
    frame_cache: RefCell<Option<Frame>>,
}

impl Tbt {
    /// The optional receiver's last 0x2A3 (`Frame::read`).
    pub fn frame(&self, parser: &Parser) -> Option<Frame> {
        Frame::read(parser, &self.frame_cache)
    }

    fn reset(&mut self) {
        self.anchor_key = None;
        self.carplay_key = None;
    }

    /// A reused short CarPlay distance belongs to the previous icon until the distance
    /// changes or another frame confirms it.
    fn carplay_pending(&mut self, values: &Values, timestamp: u64) -> bool {
        let display = get(values, "TBT_DISPLAY_TYPE", 0.0);
        let distance = get(values, "TBT_DISTANCE_TURN_POINT", 65535.0);
        let key = (get(values, "TBT_SIDE_STREET", 0.0) == 0xFFFF
            && get(values, "TBT_SCALE", 0.0) == 0
            && !u8::try_from(display).is_ok_and(|d| INACTIVE_TYPES.contains(&d))
            && (0..=CARPLAY_TRANSITION_DISTANCE_M as i64).contains(&distance))
        .then_some((display, distance));
        if key != self.carplay_key {
            let reused = matches!((key, self.carplay_key), (Some(new), Some(old)) if new.1 == old.1)
                && timestamp > self.carplay_timestamp
                && timestamp - self.carplay_timestamp <= TIMEOUT_NS;
            self.carplay_confirm_after = if reused {
                timestamp + CARPLAY_TRANSITION_CONFIRM_NS
            } else {
                0
            };
            self.carplay_key = key;
        }
        self.carplay_timestamp = timestamp;
        key.is_some() && timestamp < self.carplay_confirm_after
    }

    /// joongyu01 `_update_vehicle_navi_tbt`. Returns whether a CarPlay icon change is still
    /// unconfirmed; `out` gets the turn and `available` turns on for a decoded instruction.
    pub fn update(
        &mut self,
        frame: Option<&Frame>,
        context: (u8, bool, f64, f64),
        out: &mut TbtOutput,
        available: &mut bool,
    ) -> bool {
        let (link_class, ev4, total_distance, v_ego) = context;
        let Some(frame) = frame else {
            self.reset();
            return false;
        };
        let raw = &frame.raw;
        if raw.len() != SIZE
            || raw[3..8].iter().any(|b| *b != 0)
            || raw[22..24].iter().any(|b| *b != 0)
        {
            self.reset();
            return false;
        }
        if frame.timestamp == 0
            || frame.now < frame.timestamp
            || frame.now - frame.timestamp > TIMEOUT_NS
        {
            self.reset();
            return false;
        }
        let pending = self.carplay_pending(&frame.values, frame.timestamp);
        // Explicit TBT owns even unknown/cancel/pending icons.
        out.source = 1;
        let decoded = decode(&frame.values, link_class)
            .filter(|decoded| ev4 || !STOCK_ROUNDABOUT_TYPES.contains(&decoded.display_type));
        let Some(mut decoded) = decoded.filter(|_| !pending) else {
            self.anchor_key = None;
            // Keep the raw icon for CarrotServ's hold of a prior city turn.
            out.display_type =
                u8::try_from(get(&frame.values, "TBT_DISPLAY_TYPE", 0.0)).unwrap_or(0);
            return pending;
        };
        let raw_dist = decoded.dist_m;
        let previous = self
            .anchor_key
            .filter(|previous| previous.3 == decoded.carplay);
        if let Some(previous) =
            previous.filter(|p| !decoded.carplay && decoded.display_type == 0x43 && p.0 == 10)
        {
            // EV4 000003ac: stock guidance switches from 0x60/0x69 to a short 0x43 at the
            // roundabout entry; a distance jump starts a new turn.
            let entering = STOCK_ROUNDABOUT_TYPES.contains(&previous.1)
                && previous.2 as f64 <= ROUNDABOUT_ENTRY_MAX_M
                && link_class == ROUNDABOUT_LINK_CLASS;
            let exiting =
                previous.1 == 0x43 && raw_dist < previous.2 as f64 + ROUNDABOUT_NEW_TURN_JUMP_M;
            if raw_dist <= ROUNDABOUT_EXIT_MAX_M && (entering || exiting) {
                decoded.turn_info = 10;
            }
        }
        let key = (
            decoded.turn_info,
            decoded.display_type,
            raw_dist.round() as i64,
            decoded.carplay,
        );
        if Some(key) != previous {
            // Only a genuine step-down of the same maneuver marks a rounding boundary.
            let stepped_down =
                previous.is_some_and(|p| p.0 == key.0 && p.1 == key.1 && p.2 > key.2);
            let bias = if stepped_down && !decoded.carplay && ev4 {
                stock_bias(raw_dist, v_ego)
            } else {
                0.0
            };
            self.anchor_key = Some(key);
            self.anchor_dist = raw_dist + bias;
            self.anchor_odom = total_distance;
        }
        let traveled = (total_distance - self.anchor_odom).max(0.0);
        let mut floor = (raw_dist - decoded.step_m).max(0.0);
        if decoded.carplay && traveled > CARPLAY_STALE_MIN_M.max(2.0 * decoded.step_m) {
            // Frozen CarPlay distance: the displayed value no longer bounds the real one.
            floor = 0.0;
        }
        out.turn_info = decoded.turn_info;
        out.distance = floor.max(self.anchor_dist - traveled);
        out.next_distance = decoded.next_dist_m;
        out.display_type = decoded.display_type;
        *available = true;
        false
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn values(pairs: &[(&str, f64)]) -> Values {
        pairs.iter().map(|&(k, v)| (k.into(), v)).collect()
    }

    fn frame(pairs: &[(&str, f64)], timestamp: u64) -> Frame {
        Frame {
            values: values(pairs),
            raw: vec![0; SIZE],
            timestamp,
            now: timestamp,
        }
    }

    // joongyu01 test_ev4_tbt_overpass_right_exit_0x51_and_0x2c_direction.
    #[test]
    fn overpass_right_exit_and_straight_codes() {
        for (display, direction, link, expected) in [
            (0x51, 0x00, 0, 2),
            (0x51, 0x00, 1, 4),
            (0x2C, 0x0C, 0, 2),
            (0x2C, 0x0C, 1, 4),
            (0x2C, 0x24, 0, 9),
            (0x2C, 0x00, 0, 9),
            (0x63, 0x00, 0, 2),
        ] {
            let decoded = decode(
                &values(&[
                    ("TBT_DISPLAY_TYPE", f64::from(display)),
                    ("TBT_SIDE_STREET", 0.0),
                    ("TBT_DIRECTION", f64::from(direction)),
                    ("TBT_DISTANCE_TURN_POINT", 90.0),
                    ("TBT_SCALE", 0.0),
                    ("TBT_NEXT_DISTANCE", 500.0),
                    ("TBT_NEXT_SCALE", 0.0),
                ]),
                link,
            )
            .expect("decoded");
            assert_eq!(
                decoded.turn_info, expected,
                "{display:#x} {direction:#x} link {link}"
            );
            assert_eq!(decoded.next_dist_m, 500.0);
        }
    }

    #[test]
    fn inactive_unknown_and_kilometre_codes() {
        for display in [0x00, 0x02, 0x03, 0x08, 0x09, 0xEE] {
            let tbt = values(&[
                ("TBT_DISPLAY_TYPE", f64::from(display)),
                ("TBT_DISTANCE_TURN_POINT", 90.0),
            ]);
            assert!(decode(&tbt, 0).is_none(), "{display:#x}");
        }
        let km = values(&[
            ("TBT_DISPLAY_TYPE", 70.0),
            ("TBT_DISTANCE_TURN_POINT", 1.0),
            ("TBT_SCALE", 1.0),
            ("TBT_DIST_DECIMAL", 4.0),
        ]);
        let decoded = decode(&km, 0).expect("km");
        assert_eq!(
            (decoded.turn_info, decoded.dist_m, decoded.step_m),
            (1, 1400.0, 100.0)
        );
        assert_eq!(decoded.next_dist_m, 0.0);
    }

    // joongyu01 test_ev4_2a3_tbt_decode_mapping, the CarPlay 0x41/0x42/0x93/0x95 tests and
    // the CarPlay (0x44/0x45/0x66) and stock (0x60/0x69) roundabout branches.
    #[test]
    fn display_type_table() {
        // (display, direction, bar level, link class, side street, turn info)
        for (display, direction, bar, link, side, expected) in [
            (0x46, 0x00, 0, 5, 0, Some(1)),
            (0x47, 0x00, 0, 5, 0, Some(1)),
            (0x47, 0x00, 0, 1, 0, Some(3)),
            (0x43, 0x00, 0, 5, 0, Some(2)),
            (0x41, 0x00, 0, 1, 0, Some(3)),
            (0x42, 0x00, 0, 1, 0, Some(4)),
            (0xA1, 0x00, 0, 2, 0, Some(4)),
            (0xA4, 0x00, 0, 1, 0, Some(4)),
            (0x11, 0x00, 0, 1, 0, Some(4)),
            (0x0D, 0x00, 0, 1, 0, Some(3)),
            (0x0D, 0x00, 3, 1, 0, Some(3)),
            (0x0D, 0x2D, 3, 1, 0, Some(3)),
            (0x0D, 0x2D, 0, 2, 0, Some(3)),
            (0x0D, 0x2A, 0, 0, 0, Some(1)),
            (0x0D, 0x03, 1, 1, 0, Some(4)),
            (0x0D, 0x03, 3, 1, 0, Some(4)),
            (0x0D, 0x01, 0, 1, 0, Some(9)),
            (0x0D, 0x01, 3, 1, 0, Some(9)),
            (0xB2, 0x00, 0, 1, 0, Some(6)),
            (0x30, 0x00, 0, 1, 0, Some(6)),
            (0x48, 0x00, 0, 5, 0, Some(7)),
            (0x48, 0x00, 0, 2, 0, Some(9)),
            (0x48, 0x00, 0, 1, 0, Some(9)),
            (0x70, 0x00, 0, 5, 0, Some(8)),
            (0x72, 0x00, 0, 5, 0, Some(8)),
            (0x2C, 0x00, 0, 5, 0, Some(9)),
            (0x2E, 0x00, 0, 5, 0, Some(9)),
            (0x4C, 0x00, 0, 5, 0, Some(9)),
            (0x54, 0x00, 0, 5, 0, Some(9)),
            (0x58, 0x00, 0, 1, 0, Some(9)),
            (0x5B, 0x00, 0, 5, 0, Some(9)),
            (0x73, 0x00, 0, 5, 0, Some(9)),
            (0x77, 0x00, 0, 5, 0, Some(9)),
            (0xB7, 0x00, 0, 1, 0, Some(9)),
            (0x08, 0x00, 0, 5, 0, None),
            (0x09, 0x00, 0, 5, 0, None),
            (0x03, 0x00, 0, 5, 0, None),
            (0x02, 0x00, 0, 5, 0, None),
            (0x99, 0x00, 0, 5, 0, None),
            // CarPlay TMap: 0x41 is straight on, 0x93/0x95 right ramps, 0x42 a slight right
            // off controlled-access roads.
            (0x41, 0x00, 0, 0, 0xFFFF, Some(9)),
            (0x93, 0x00, 0, 0, 0xFFFF, Some(4)),
            (0x95, 0x00, 0, 0, 0xFFFF, Some(4)),
            (0x42, 0x00, 0, 0, 0xFFFF, Some(2)),
            (0x42, 0x00, 0, 1, 0xFFFF, Some(4)),
            (0x42, 0x00, 0, 2, 0xFFFF, Some(4)),
            (0x42, 0x00, 0, 0, 0, Some(4)),
            (0x44, 0x00, 0, 5, 0xFFFF, Some(10)),
            (0x45, 0x00, 0, 5, 0xFFFF, Some(10)),
            (0x66, 0x00, 0, 5, 0xFFFF, Some(10)),
            (0x44, 0x00, 0, 5, 0, None),
            (0x66, 0x00, 0, 5, 0, None),
            (0x60, 0x00, 0, 5, 0, Some(10)),
            (0x69, 0x00, 0, 5, 0, Some(10)),
            (0x60, 0x00, 0, 5, 0xFFFF, None),
        ] {
            let decoded = decode(
                &values(&[
                    ("TBT_DISPLAY_TYPE", f64::from(display)),
                    ("TBT_DIRECTION", f64::from(direction)),
                    ("TBT_BAR_GRAPH_LEVEL", f64::from(bar)),
                    ("TBT_SIDE_STREET", f64::from(side)),
                    ("TBT_DISTANCE_TURN_POINT", 180.0),
                    ("TBT_SCALE", 0.0),
                    ("TBT_DIST_DECIMAL", 0.0),
                    ("TBT_NEXT_DISTANCE", 2.0),
                    ("TBT_NEXT_SCALE", 1.0),
                    ("TBT_NEXT_DIST_DECIMAL", 4.0),
                ]),
                link,
            );
            let case = format!("{display:#x} {direction:#x} bar {bar} link {link} side {side:#x}");
            assert_eq!(decoded.map(|d| d.turn_info), expected, "{case}");
            if let Some(decoded) = decoded {
                let step = if side == 0xFFFF { 5.0 } else { 10.0 };
                assert_eq!(
                    (decoded.dist_m, decoded.step_m, decoded.next_dist_m),
                    (180.0, step, 2400.0),
                    "{case}"
                );
            }
        }
    }

    fn step(
        tbt: &mut Tbt,
        timestamp: u64,
        code: f64,
        distance: f64,
        link: u8,
        side: f64,
        ev4: bool,
    ) -> i8 {
        let mut out = TbtOutput::default();
        let mut available = false;
        let frame = frame(
            &[
                ("TBT_DISPLAY_TYPE", code),
                ("TBT_SIDE_STREET", side),
                ("TBT_DISTANCE_TURN_POINT", distance),
            ],
            timestamp,
        );
        tbt.update(
            Some(&frame),
            (link, ev4, 0.0, 0.0),
            &mut out,
            &mut available,
        );
        out.turn_info
    }

    // joongyu01 test_ev4_stock_roundabout_tbt_preserves_confirmed_exit.
    #[test]
    fn stock_roundabout_keeps_the_confirmed_exit() {
        for approach in [0x60, 0x69] {
            for (exit_link, side, expected) in [(6, 0.0, 10), (5, 0.0, 2), (6, 65535.0, 2)] {
                let mut tbt = Tbt::default();
                let s = 1_000_000_000;
                assert_eq!(
                    step(&mut tbt, s, f64::from(approach), 700.0, 5, 65535.0, true),
                    -1
                );
                assert_eq!(
                    step(
                        &mut tbt,
                        s + 200_000_000,
                        f64::from(approach),
                        700.0,
                        5,
                        0.0,
                        true
                    ),
                    10
                );
                assert_eq!(
                    step(
                        &mut tbt,
                        s + 400_000_000,
                        f64::from(approach),
                        5.0,
                        5,
                        0.0,
                        true
                    ),
                    10
                );
                assert_eq!(
                    step(
                        &mut tbt,
                        s + 600_000_000,
                        0x43 as f64,
                        30.0,
                        exit_link,
                        side,
                        true
                    ),
                    expected
                );
                assert_eq!(
                    step(&mut tbt, s + 800_000_000, 0x43 as f64, 5.0, 5, 0.0, true),
                    expected
                );
                assert_eq!(
                    step(&mut tbt, s + 1_000_000_000, 0x43 as f64, 45.0, 5, 0.0, true),
                    2
                );
                assert_eq!(
                    step(
                        &mut tbt,
                        s + 1_200_000_000,
                        f64::from(approach),
                        5.0,
                        5,
                        0.0,
                        true
                    ),
                    10
                );
                assert_eq!(
                    step(&mut tbt, s + 1_400_000_000, 9.0, 0.0, 5, 0.0, true),
                    -1
                );
                assert_eq!(
                    step(&mut tbt, s + 1_600_000_000, 0x43 as f64, 30.0, 6, 0.0, true),
                    2
                );
                // The stock roundabout icons are validated for EV4 only.
                assert_eq!(
                    step(
                        &mut tbt,
                        s + 1_800_000_000,
                        f64::from(approach),
                        700.0,
                        5,
                        0.0,
                        false
                    ),
                    -1
                );
            }
        }
    }

    #[test]
    fn protocol_and_freshness_gate_the_instruction() {
        let good = frame(
            &[
                ("TBT_DISPLAY_TYPE", 70.0),
                ("TBT_DISTANCE_TURN_POINT", 100.0),
            ],
            1_000_000_000,
        );
        let mut reserved = frame(
            &[
                ("TBT_DISPLAY_TYPE", 70.0),
                ("TBT_DISTANCE_TURN_POINT", 100.0),
            ],
            1_000_000_000,
        );
        reserved.raw[3] = 1;
        let mut short = frame(
            &[
                ("TBT_DISPLAY_TYPE", 70.0),
                ("TBT_DISTANCE_TURN_POINT", 100.0),
            ],
            1_000_000_000,
        );
        short.raw.truncate(8);
        let mut expired = frame(
            &[
                ("TBT_DISPLAY_TYPE", 70.0),
                ("TBT_DISTANCE_TURN_POINT", 100.0),
            ],
            1_000_000_000,
        );
        expired.now = 4_000_000_000;
        for (frame, expected) in [
            (Some(&good), 1),
            (Some(&reserved), -1),
            (Some(&short), -1),
            (Some(&expired), -1),
            (None, -1),
        ] {
            let mut out = TbtOutput::default();
            let mut available = false;
            Tbt::default().update(frame, (5, false, 0.0, 0.0), &mut out, &mut available);
            assert_eq!(out.turn_info, expected);
            assert_eq!(available, expected == 1);
            assert_eq!(out.source, u8::from(expected == 1));
        }
    }

    #[test]
    fn carplay_icon_with_a_reused_distance_waits_for_confirmation() {
        let mut tbt = Tbt::default();
        let mut out = TbtOutput::default();
        let mut available = false;
        let carplay = |code: f64, timestamp: u64| {
            frame(
                &[
                    ("TBT_DISPLAY_TYPE", code),
                    ("TBT_SIDE_STREET", 65535.0),
                    ("TBT_DISTANCE_TURN_POINT", 80.0),
                ],
                timestamp,
            )
        };
        assert!(!tbt.update(
            Some(&carplay(70.0, 1_000_000_000)),
            (0, false, 0.0, 0.0),
            &mut out,
            &mut available
        ));
        assert_eq!(out.turn_info, 1);
        // The next icon arrives with the old distance: held back for 150 ms.
        let mut out = TbtOutput::default();
        assert!(tbt.update(
            Some(&carplay(67.0, 1_050_000_000)),
            (0, false, 0.0, 0.0),
            &mut out,
            &mut available
        ));
        assert_eq!((out.turn_info, out.display_type, out.source), (-1, 67, 1));
        let mut out = TbtOutput::default();
        assert!(!tbt.update(
            Some(&carplay(67.0, 1_210_000_000)),
            (0, false, 0.0, 0.0),
            &mut out,
            &mut available
        ));
        assert_eq!(out.turn_info, 2);
    }

    #[test]
    fn distance_is_dead_reckoned_from_the_anchor() {
        let mut tbt = Tbt::default();
        let stock = |distance: f64, timestamp: u64| {
            frame(
                &[
                    ("TBT_DISPLAY_TYPE", 70.0),
                    ("TBT_DISTANCE_TURN_POINT", distance),
                ],
                timestamp,
            )
        };
        let mut out = TbtOutput::default();
        let mut available = false;
        tbt.update(
            Some(&stock(500.0, 1_000_000_000)),
            (0, true, 0.0, 20.0),
            &mut out,
            &mut available,
        );
        assert_eq!(out.distance, 500.0);
        // 50 m later the display still says 500: dead-reckoned, floored at 500 - 100.
        tbt.update(
            Some(&stock(500.0, 3_000_000_000)),
            (0, true, 50.0, 20.0),
            &mut out,
            &mut available,
        );
        assert_eq!(out.distance, 450.0);
        tbt.update(
            Some(&stock(500.0, 5_000_000_000)),
            (0, true, 200.0, 20.0),
            &mut out,
            &mut available,
        );
        assert_eq!(out.distance, 400.0);
        // EV4 step down to 400: the true distance is 400 + max(30, 50 - 0.6 * 20) = 438.
        tbt.update(
            Some(&stock(400.0, 5_200_000_000)),
            (0, true, 201.0, 20.0),
            &mut out,
            &mut available,
        );
        assert_eq!(out.distance, 438.0);
        // Other cars keep the displayed value.
        let mut other = Tbt::default();
        other.update(
            Some(&stock(500.0, 1_000_000_000)),
            (0, false, 0.0, 20.0),
            &mut out,
            &mut available,
        );
        other.update(
            Some(&stock(400.0, 1_200_000_000)),
            (0, false, 1.0, 20.0),
            &mut out,
            &mut available,
        );
        assert_eq!(out.distance, 400.0);
    }

    #[test]
    fn frozen_carplay_distance_keeps_counting_down() {
        let mut tbt = Tbt::default();
        let mut out = TbtOutput::default();
        let mut available = false;
        let carplay = |timestamp: u64| {
            frame(
                &[
                    ("TBT_DISPLAY_TYPE", 70.0),
                    ("TBT_SIDE_STREET", 65535.0),
                    ("TBT_DISTANCE_TURN_POINT", 416.0),
                ],
                timestamp,
            )
        };
        tbt.update(
            Some(&carplay(1_000_000_000)),
            (0, false, 0.0, 0.0),
            &mut out,
            &mut available,
        );
        tbt.update(
            Some(&carplay(1_500_000_000)),
            (0, false, 50.0, 0.0),
            &mut out,
            &mut available,
        );
        assert_eq!(out.distance, 411.0);
        tbt.update(
            Some(&carplay(2_000_000_000)),
            (0, false, 100.0, 0.0),
            &mut out,
            &mut available,
        );
        assert_eq!(out.distance, 316.0);
    }
}
