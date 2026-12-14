//! carrot 5ab1b474d `bluetooth_tap.py`: bounded native remote indication. The
//! observer never initiates steering; it only keeps an explicit remote tap's
//! lamp through three flashes, or through the lane change it admitted.
use openpilot_cereal::car_capnp::car_state;

pub const MIN_FLASHES: u32 = 3;
pub const FLASH_TIMEOUT: f64 = 4.0;
pub const LANE_TIMEOUT: f64 = 15.0;

/// modelV2 `laneChangeState`/`laneChangeDirection` as carrot's strings;
/// `unknown` without a valid model.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LaneState {
    pub phase: &'static str,
    pub direction: &'static str,
}

impl LaneState {
    pub const UNKNOWN: Self = Self {
        phase: "unknown",
        direction: "none",
    };
}

#[derive(Clone, Debug)]
pub struct BluetoothTap {
    created: f64,
    /// 1 left, 2 right.
    direction: u8,
    pub device: String,
    first_sent: Option<f64>,
    pub flashes: u32,
    on_since: Option<f64>,
    may_follow: bool,
    pub lane_started: bool,
    pub lane_finished: bool,
}

impl BluetoothTap {
    pub fn new(now: f64, direction: u8, device: String, lane: LaneState) -> Self {
        Self {
            created: now,
            direction,
            device,
            first_sent: None,
            flashes: 0,
            on_since: None,
            may_follow: matches!(lane.phase, "off" | "preLaneChange"),
            lane_started: false,
            lane_finished: false,
        }
    }

    /// A recovered acknowledgement restarts neither deadline nor flash count.
    pub fn sent(&mut self, now: f64) {
        self.first_sent.get_or_insert(now);
    }

    pub fn permission(&self, now: f64) -> bool {
        if self.lane_finished || now < self.created {
            return false;
        }
        match self.first_sent {
            Some(first) if self.lane_started => (0. ..LANE_TIMEOUT).contains(&(now - first)),
            Some(first) => (0. ..1.).contains(&(now - first)),
            None => !self.lane_started && now - self.created < 1.6,
        }
    }

    pub fn update(
        &mut self,
        now: f64,
        cs: car_state::Reader<'_>,
        lane: LaneState,
        lateral_active: bool,
    ) -> bool {
        let Some(first) = self.first_sent else {
            return (0. ..1.6).contains(&(now - self.created));
        };
        let elapsed = now - first;
        if !(0. ..LANE_TIMEOUT).contains(&elapsed) {
            return false;
        }
        // blinkerLamp is the raw CAN lamp phase, unlike the smoothed blinkers.
        let lamp = cs.get_blinker_lamp();
        if lamp == self.direction {
            self.on_since.get_or_insert(now);
        } else if lamp == 0 {
            if self.on_since.is_some_and(|since| now - since >= 0.1) {
                self.flashes += 1;
            }
            self.on_since = None;
        } else {
            return false;
        }
        let changing = matches!(lane.phase, "laneChangeStarting" | "laneChangeFinishing");
        let matching = lane.direction == if self.direction == 1 { "left" } else { "right" };
        let lamps = u8::from(cs.get_left_blinker()) + 2 * u8::from(cs.get_right_blinker());
        if !self.lane_started
            && self.may_follow
            && self.permission(now)
            && lateral_active
            && lane.phase == "laneChangeStarting"
            && matching
            && lamps == self.direction
        {
            self.lane_started = true;
        }
        if self.lane_started && !self.lane_finished {
            let sign = if self.direction == 1 { 1. } else { -1. };
            let opposite_torque =
                cs.get_steering_pressed() && f64::from(cs.get_steering_torque()) * sign < 0.;
            if !lateral_active
                || cs.get_cruise_cancel_state()
                || opposite_torque
                || lane.phase == "unknown"
                || (changing && !matching)
            {
                return false;
            }
            if changing {
                return true;
            }
            // Never join the next change or renew steering permission.
            self.lane_finished = true;
        }
        // Stop on the third falling edge unless the admitted change is still
        // running; missing or stuck phase feedback has a finite timeout.
        self.flashes < MIN_FLASHES && elapsed < FLASH_TIMEOUT
    }
}
