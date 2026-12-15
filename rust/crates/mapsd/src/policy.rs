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
}
