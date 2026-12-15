//! carrot 51058773 `canfd_signals.py`: optional Hyundai CAN-FD observations,
//! each with an explicit length and freshness.
use super::{parser_inputs::Channel, parser_inputs::Inputs, wire::Values, Error};

/// carrot `fresh_values`: the message values when the parser has no bus timeout,
/// the last frame has `size` bytes and it arrived within `max_age` ns of `now`.
pub fn fresh_values(
    inputs: &Inputs,
    channel: Channel,
    name: &str,
    size: usize,
    now: u64,
    max_age: u64,
) -> Result<Option<Values>, Error> {
    if !inputs.message_fresh(channel, name, size, now, max_age) {
        return Ok(None);
    }
    inputs.values(channel, name).map(Some)
}

/// Front-corner BSD (0x1E5): `None` while the channel was never admitted; an
/// admitted channel that goes stale blocks both sides (loss is not clearance).
pub fn front_bsd(inputs: &Inputs, now: u64) -> Result<Option<[bool; 2]>, Error> {
    let Some(&(channel, name)) = inputs.captures.get("blindspots_front_corner_1") else {
        return Ok(None);
    };
    Ok(Some(
        match fresh_values(inputs, channel, name, 16, now, 150_000_000)? {
            Some(values) => [
                values.get("INDICATOR_LEFT").is_some_and(|v| *v != 0.),
                values.get("INDICATOR_RIGHT").is_some_and(|v| *v != 0.),
            ],
            None => [true, true],
        },
    ))
}

/// 0x125 carries an unsigned rate magnitude on the shared CAN-FD layout; its
/// direction comes from the same sensor's angle change.
#[derive(Default)]
pub struct SteeringRateSign {
    angle: Option<f64>,
    stamp: u64,
    sign: f64,
}

impl SteeringRateSign {
    pub fn update(&mut self, inputs: &Inputs, now: u64) -> Result<f64, Error> {
        let Some(values) = fresh_values(
            inputs,
            Channel::Pt,
            "STEERING_SENSORS",
            16,
            now,
            150_000_000,
        )?
        else {
            *self = Self::default();
            return Ok(0.);
        };
        let stamp = inputs.stamp(Channel::Pt, "STEERING_SENSORS");
        let angle = -values.get("STEERING_ANGLE").copied().unwrap_or(0.);
        if stamp > self.stamp {
            match self.angle {
                Some(previous) if stamp - self.stamp <= 150_000_000 => {
                    let delta = angle - previous;
                    if delta.abs() > 1e-3 {
                        self.sign = delta.signum();
                    }
                }
                _ => self.sign = 0.,
            }
            self.angle = Some(angle);
            self.stamp = stamp;
        }
        Ok(values.get("STEERING_RATE").copied().unwrap_or(0.) * self.sign)
    }
}

/// carrot `ev4_lane_position`: the KIA_EV4 camera's lane estimate as (lane
/// counted from the left, lane count); `(0, 0)` when unknown or stale.
pub fn ev4_lane_position(inputs: &Inputs, now: u64) -> Result<(u8, u8), Error> {
    let Some(&(channel, name)) = inputs.captures.get("adrv_0x1ea") else {
        return Ok((0, 0));
    };
    let Some(values) = fresh_values(inputs, channel, name, 32, now, 150_000_000)? else {
        return Ok((0, 0));
    };
    Ok(ev4_lane(values.get("SET_ME_FF").copied().unwrap_or(0.)))
}

/// The shared DBC calls ADRV_0x1ea byte 15 SET_ME_FF; on EV4 its nibbles vary
/// independently.
fn ev4_lane(packed: f64) -> (u8, u8) {
    let packed = packed as u8;
    let (lane, count) = (packed >> 4, packed & 0xF);
    if (1..=count).contains(&lane) && count < 15 {
        (lane, count)
    } else {
        (0, 0)
    }
}

#[cfg(test)]
mod tests {
    // Port of test_canfd_basic_signals.py::test_ev4_camera_lane_position.
    #[test]
    fn ev4_camera_lane_position() {
        for (packed, expected) in [
            (0x12, (1, 2)),
            (0x23, (2, 3)),
            (0x55, (5, 5)),
            (0xff, (0, 0)),
            (0xf4, (0, 0)),
            (0x32, (0, 0)),
            (0x0, (0, 0)),
        ] {
            assert_eq!(super::ev4_lane(f64::from(packed)), expected, "{packed:#x}");
        }
    }
}
