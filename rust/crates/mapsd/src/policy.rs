//! mapsd.py's loop decisions: when stock navigation synthesizes the route map,
//! and how a failed map is retried.
use crate::Error;

pub const MAP_RETRY_MIN_SECONDS: f64 = 2.;
pub const MAP_RETRY_MAX_SECONDS: f64 = 30.;
pub const MAP_RESET_AFTER_FAILURES: u32 = 5;

/// (retry delay s, rebuild the renderer and tile source) after the
/// `failures`-th consecutive map failure. A tile download failure on a patchy
/// hotspot used to drop every decoded tile and publish a black map for 30 s;
/// on 0000039c (2026-11-30) the nav model drove 25 minutes on an empty map.
/// Network and file errors keep the cache and retry quickly; other errors or a
/// persistent outage rebuild.
pub fn map_retry_policy(error: &Error, failures: u32) -> (f64, bool) {
    let doublings = failures.saturating_sub(1).min(4) as i32;
    let delay = (MAP_RETRY_MIN_SECONDS * 2f64.powi(doublings)).min(MAP_RETRY_MAX_SECONDS);
    let network = matches!(error, Error::Io(_) | Error::Remote(_));
    (delay, !network || failures >= MAP_RESET_AFTER_FAILURES)
}

/// ATC needs the city-turn angle even when nothing wants the map image (no
/// Jetson or USB GPU attached): stock navigation then probes the road graph
/// this often (s).
pub const TURN_PROBE_INTERVAL_S: f64 = 0.5;

/// The carrotMan fields the stock-navi gate reads.
#[derive(Clone, Copy, Debug, Default)]
pub struct CarrotManNavi {
    pub vehicle_navi_available: bool,
    pub x_turn_info: i32,
    /// nGoPosDist > 0 or nGoPosTime > 0: a destination is being guided.
    pub goal: bool,
    pub external_route_active: bool,
}

/// What mapsd.py's `stock_navi_map_active` reads.
#[derive(Clone, Copy, Debug, Default)]
pub struct StockNavi {
    /// `VehicleNaviRouteDrive`.
    pub enabled: bool,
    /// No navRoute geometry is selected. carrot also waits for a stamped
    /// navRoute id; carrot_man here does not stamp one.
    pub no_route: bool,
    /// A valid navInstructionCarrot younger than 2 s.
    pub fresh_tbt: bool,
    /// carrotNavi alive, valid and connected.
    pub carrot_navi_connected: bool,
    /// carrotMan while valid.
    pub carrot_man: Option<CarrotManNavi>,
    /// A valid carState with vehicleNaviTurnInfo 9 (straight) or 10 (roundabout).
    pub guidance_only: bool,
}

impl StockNavi {
    /// True when the stock-navi 0x2A3 TBT should synthesize a local Mapbox-tile route.
    pub fn active(&self) -> bool {
        if !(self.enabled && self.no_route && self.fresh_tbt) || self.carrot_navi_connected {
            return false;
        }
        self.carrot_man.is_some_and(|cm| {
            cm.vehicle_navi_available
                && (cm.x_turn_info > 0 || self.guidance_only)
                && !cm.goal
                && !cm.external_route_active
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn network_failures_keep_the_renderer_and_back_off() {
        let offline = Error::Remote("Mapbox tiles unavailable".into());
        let delays: Vec<f64> = (1..MAP_RESET_AFTER_FAILURES)
            .map(|failures| {
                let (delay, reset) = map_retry_policy(&offline, failures);
                assert!(!reset);
                delay
            })
            .collect();
        assert_eq!(delays, [2., 4., 8., 16.]);
        assert_eq!(
            map_retry_policy(&offline, MAP_RESET_AFTER_FAILURES),
            (30., true)
        );
        assert_eq!(map_retry_policy(&offline, 10_000), (30., true));
        let io = Error::Io(std::io::Error::other("disk"));
        assert_eq!(map_retry_policy(&io, 1), (2., false));
    }

    #[test]
    fn other_failures_still_rebuild() {
        assert_eq!(
            map_retry_policy(&Error::Format("invalid MVT line geometry"), 1),
            (2., true)
        );
    }

    fn gate() -> StockNavi {
        StockNavi {
            enabled: true,
            no_route: true,
            fresh_tbt: true,
            carrot_navi_connected: false,
            carrot_man: Some(CarrotManNavi {
                vehicle_navi_available: true,
                x_turn_info: 2,
                goal: false,
                external_route_active: false,
            }),
            guidance_only: false,
        }
    }

    #[test]
    fn stock_navi_draws_only_without_another_route_owner() {
        assert!(gate().active());
        let mut g = gate();
        g.enabled = false;
        assert!(!g.active());
        let mut g = gate();
        g.no_route = false;
        assert!(!g.active(), "a navRoute geometry is drawn instead");
        let mut g = gate();
        g.fresh_tbt = false;
        assert!(!g.active());
        let mut g = gate();
        g.carrot_navi_connected = true;
        assert!(!g.active());
        let mut g = gate();
        g.carrot_man = None;
        assert!(!g.active());
        for change in [
            |cm: &mut CarrotManNavi| cm.external_route_active = true,
            |cm: &mut CarrotManNavi| cm.goal = true,
            |cm: &mut CarrotManNavi| cm.vehicle_navi_available = false,
            |cm: &mut CarrotManNavi| cm.x_turn_info = 0,
        ] {
            let mut g = gate();
            change(g.carrot_man.as_mut().unwrap());
            assert!(!g.active());
        }
    }

    #[test]
    fn carplay_guidance_without_a_turn_still_draws() {
        for guidance in [true, false] {
            let mut g = gate();
            g.carrot_man.as_mut().unwrap().x_turn_info = -1;
            g.guidance_only = guidance;
            assert_eq!(g.active(), guidance);
        }
    }
}
