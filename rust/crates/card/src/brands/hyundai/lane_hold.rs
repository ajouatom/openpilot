//! Where lane changes are banned: carState.naviRoundabout and naviTunnel.
//! Port of joongyu01/carrot-wip-dev carstate `_update_roundabout` and
//! `_update_tunnel` (28bd7604e). card's kick_pulse reads both.
use super::{state::State, Error};
use openpilot_cereal::car_capnp::car_state;

/// The stock cluster's roundabout sign (0x162 SIGNS 24) is a 5 s pulse, not
/// "inside": turns ran from 5 s before to 17 s after its rise.
const ROUNDABOUT_HOLD_FRAMES: u32 = 2000;
/// Motorway pre-notices come at 80-118 km/h with no turn.
const ROUNDABOUT_MAX_SPEED: f64 = 60. / 3.6;
/// The stock navigation's no-lane-change notice (0x162 SIGNS 16) comes up to
/// about a minute before the tunnel.
const TUNNEL_NOTICE_FRAMES: u32 = 6000;

#[derive(Default)]
pub struct LaneHold {
    signs: f64,
    roundabout_frames: u32,
    tunnel_notice_frames: u32,
    tunnel_banned: bool,
}

impl LaneHold {
    /// One 10 ms frame. `signs`: the stock 0x162 SIGNS (0 without the
    /// message); `tunnel`: 0x4A3 TunnelExist is set, which alone is every
    /// tunnel and underpass. Returns `[naviRoundabout, naviTunnel]` for the
    /// `[RoundaboutLaneChangeHold, TunnelLaneChangeHold]` settings.
    pub fn update(
        &mut self,
        signs: f64,
        tunnel: bool,
        v_ego: f64,
        settings: [bool; 2],
    ) -> [bool; 2] {
        if signs == 24. && self.signs != 24. {
            self.roundabout_frames = ROUNDABOUT_HOLD_FRAMES;
        }
        self.signs = signs;
        self.roundabout_frames = self.roundabout_frames.saturating_sub(1);
        self.tunnel_notice_frames = if signs == 16. {
            TUNNEL_NOTICE_FRAMES
        } else {
            self.tunnel_notice_frames.saturating_sub(1)
        };
        // Only a tunnel announced as no-lane-change counts.
        if !tunnel {
            self.tunnel_banned = false;
        } else if self.tunnel_notice_frames > 0 {
            self.tunnel_banned = true;
        }
        [
            settings[0] && self.roundabout_frames > 0 && v_ego < ROUNDABOUT_MAX_SPEED,
            settings[1] && self.tunnel_banned,
        ]
    }
}

/// carState.naviRoundabout / naviTunnel from the stock 0x162 and 0x4A3.
pub fn update(state: &mut State, mut ret: car_state::Builder<'_>) -> Result<(), Error> {
    // The two settings are read once a second.
    if state.lane_hold_refresh == 0 {
        state.lane_hold_settings = [
            state
                .settings
                .get_bool("RoundaboutLaneChangeHold")
                .unwrap_or(false),
            state
                .settings
                .get_bool("TunnelLaneChangeHold")
                .unwrap_or(false),
        ];
    }
    state.lane_hold_refresh = (state.lane_hold_refresh + 1) % 100;
    let signs = state
        .inputs
        .captured("ccnc_0x162")?
        .and_then(|data| data.get("SIGNS").copied())
        .unwrap_or(0.);
    let tunnel = state
        .inputs
        .captured("hda_info_4a3")?
        .and_then(|data| data.get("TunnelExist").copied())
        .is_some_and(|value| value > 0.);
    let v_ego = f64::from(ret.reborrow_as_reader().get_v_ego());
    let [roundabout, banned] =
        state
            .lane_hold
            .update(signs, tunnel, v_ego, state.lane_hold_settings);
    ret.set_navi_roundabout(roundabout);
    ret.set_navi_tunnel(banned);
    Ok(())
}

/// joongyu01/carrot-wip-dev carstate `_cluster_speed_limit`: the road-limit
/// sign the cluster shows (0x162 SPEEDLIMIT) in km/h, 0 when blank, stale or
/// unknown. The cached values outlive the message, so a frame from the last
/// second is required. Read only by AutoRoadSpeedOnEngage.
pub fn cluster_speed_limit(state: &State, now: u64) -> Result<f64, Error> {
    let Some(&(channel, name)) = state.inputs.captures.get("ccnc_0x162") else {
        return Ok(0.);
    };
    if !state
        .inputs
        .message_fresh(channel, name, 32, now, 1_000_000_000)
    {
        return Ok(0.);
    }
    let raw = state
        .inputs
        .captured("ccnc_0x162")?
        .and_then(|data| data.get("SPEEDLIMIT").copied())
        .unwrap_or(0.);
    Ok(sign_kph(raw, state.metric))
}

/// 0 and 255 are no sign; an imperial cluster shows mph.
fn sign_kph(raw: f64, metric: bool) -> f64 {
    if !(0. < raw && raw < 255.) {
        0.
    } else if metric {
        raw
    } else {
        raw * 1.609344
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const ON: [bool; 2] = [true, true];

    #[test]
    fn the_cluster_sign_is_blank_at_0_and_255_and_mph_on_an_imperial_cluster() {
        assert_eq!(sign_kph(0., true), 0.);
        assert_eq!(sign_kph(255., true), 0.);
        assert_eq!(sign_kph(50., true), 50.);
        assert!((sign_kph(30., false) - 48.28032).abs() < 1e-9);
    }

    #[test]
    fn a_roundabout_sign_holds_for_twenty_seconds_below_60_kph() {
        let mut hold = LaneHold::default();
        assert_eq!(hold.update(0., false, 10., ON), [false, false]);
        // the rise starts the hold; the sign itself lasts 5 s
        for _ in 0..500 {
            assert!(hold.update(24., false, 10., ON)[0]);
        }
        let mut frames = 500;
        while hold.update(0., false, 10., ON)[0] {
            frames += 1;
        }
        assert_eq!(frames, ROUNDABOUT_HOLD_FRAMES - 1);
        // a sign that stays up does not start a second hold
        assert!(!hold.update(0., false, 10., ON)[0]);
    }

    #[test]
    fn a_roundabout_sign_at_motorway_speed_or_with_the_setting_off_is_ignored() {
        let mut hold = LaneHold::default();
        assert!(!hold.update(24., false, 25., ON)[0], "90 km/h pre-notice");
        assert!(
            hold.update(24., false, 10., ON)[0],
            "slowed down inside the hold"
        );
        let mut hold = LaneHold::default();
        assert!(!hold.update(24., false, 10., [false, true])[0]);
    }

    #[test]
    fn only_an_announced_tunnel_bans_lane_changes() {
        let mut hold = LaneHold::default();
        // every tunnel and underpass sets TunnelExist: no notice, no ban
        assert!(!hold.update(0., true, 20., ON)[1]);
        assert!(!hold.update(0., false, 20., ON)[1]);
        // the notice, then the tunnel within a minute
        hold.update(16., false, 20., ON);
        for _ in 0..3000 {
            assert!(!hold.update(0., false, 20., ON)[1], "not in the tunnel yet");
        }
        assert!(hold.update(0., true, 20., ON)[1]);
        // banned to the end of the tunnel, however long it is
        for _ in 0..10_000 {
            assert!(hold.update(0., true, 20., ON)[1]);
        }
        assert!(!hold.update(0., false, 20., ON)[1]);
        // the setting off
        let mut hold = LaneHold::default();
        hold.update(16., false, 20., ON);
        assert!(!hold.update(0., true, 20., [true, false])[1]);
    }

    #[test]
    fn a_notice_older_than_a_minute_no_longer_counts() {
        let mut hold = LaneHold::default();
        hold.update(16., false, 20., ON);
        for _ in 0..TUNNEL_NOTICE_FRAMES {
            hold.update(0., false, 20., ON);
        }
        assert!(!hold.update(0., true, 20., ON)[1]);
    }
}
