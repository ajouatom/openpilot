//! carrot-wip 7e1a80319 `test_driving_mode.py`, scenario for scenario.
use super::{DrivingMode, DrivingModeDetector, TrafficSample};
use crate::lead::Lead;

/// One repeated sample; speeds in km/h like the Python helper.
#[derive(Clone, Copy)]
struct Step {
    ego: f64,
    lead_speed: f64,
    distance: f64,
    status: bool,
    track: i32,
    valid: bool,
    dt: f64,
    lead_accel: f64,
}

impl Default for Step {
    fn default() -> Self {
        Self {
            ego: 0.,
            lead_speed: 0.,
            distance: 8.,
            status: true,
            track: 42,
            valid: true,
            dt: 0.05,
            lead_accel: 0.,
        }
    }
}

fn at(ego: f64, lead_speed: f64, distance: f64) -> Step {
    Step {
        ego,
        lead_speed,
        distance,
        ..Step::default()
    }
}

/// Feeds `seconds` of `step` and returns whether Safe is held.
fn advance(detector: &mut DrivingModeDetector, seconds: f64, step: Step) -> bool {
    let sample = TrafficSample {
        valid: step.valid,
        dt: step.dt,
        ego_speed: step.ego / 3.6,
        lead: Lead {
            status: step.status,
            v_lead: step.lead_speed / 3.6,
            d_rel: step.distance,
            v_rel: (step.lead_speed - step.ego) / 3.6,
            radar: true,
            radar_track_id: step.track,
            a_lead_k: step.lead_accel,
            ..Lead::default()
        },
    };
    for _ in 0..(seconds / step.dt).round() as usize {
        detector.update(&sample);
    }
    detector.congested
}

fn safe() -> DrivingModeDetector {
    let mut detector = DrivingModeDetector::default();
    advance(&mut detector, 0.4, Step::default());
    detector
}

#[test]
fn mode_never_increases_or_enables_user_response() {
    for (mode, ceiling) in [
        (DrivingMode::Eco, 2),
        (DrivingMode::Safe, 3),
        (DrivingMode::Normal, 5),
        (DrivingMode::High, 5),
    ] {
        for requested in 0..6 {
            assert_eq!(mode.lead_response(requested, false), requested.min(ceiling));
            let refined = if ceiling == 3 { 5 } else { ceiling };
            assert_eq!(mode.lead_response(requested, true), requested.min(refined));
        }
    }
}

#[test]
fn stopped_lead_enters_safe_promptly_at_different_update_rates() {
    for dt in [0.025, 0.05, 0.1] {
        let mut detector = DrivingModeDetector::default();
        let step = Step {
            dt,
            ..Step::default()
        };
        assert!(!advance(&mut detector, 0.2, step), "{dt}");
        assert!(advance(&mut detector, 0.2, step), "{dt}");
    }
}

#[test]
fn stopped_lead_gets_safe_before_close_range_at_road_speed() {
    let far = |ego| Step {
        ego,
        distance: 100.,
        ..Step::default()
    };
    assert!(advance(&mut DrivingModeDetector::default(), 0.4, far(80.)));
    assert!(!advance(&mut DrivingModeDetector::default(), 10., far(5.)));
}

#[test]
fn moving_queue_enters_without_a_full_stop() {
    let mut detector = DrivingModeDetector::default();
    assert!(!advance(&mut detector, 7., at(20., 20., 25.)));
    assert!(advance(&mut detector, 1.2, at(20., 20., 25.)));
}

#[test]
fn separate_slow_fragments_do_not_accumulate_into_a_queue() {
    let mut detector = DrivingModeDetector::default();
    for _ in 0..4 {
        assert!(!advance(&mut detector, 4., at(20., 20., 25.)));
        assert!(!advance(&mut detector, 1., at(50., 50., 35.)));
    }
}

#[test]
fn repeated_short_launches_preserve_safe() {
    let mut detector = DrivingModeDetector::default();
    assert!(advance(&mut detector, 0.4, Step::default()));
    for _ in 0..8 {
        assert!(advance(&mut detector, 2., at(20., 30., 35.)));
        assert!(advance(&mut detector, 2., at(10., 8., 16.)));
        assert!(advance(&mut detector, 0.5, Step::default()));
    }
}

#[test]
fn sustained_lead_acceleration_releases_safe_before_flow_recovery() {
    for dt in [0.025, 0.05, 0.1] {
        for (automatic, base) in [(1, DrivingMode::Normal), (2, DrivingMode::Eco)] {
            for lead_accel in [1.1, 1.6] {
                let stopped = Step {
                    dt,
                    ..Step::default()
                };
                let accelerating = Step {
                    dt,
                    lead_accel,
                    ..at(10., 10., 16.)
                };
                let mut detector = DrivingModeDetector::default();
                advance(&mut detector, 0.4, stopped);
                assert!(advance(&mut detector, 0.4, accelerating));
                assert!(!advance(&mut detector, 0.2, accelerating));
                assert_eq!(detector.mode(automatic), base);
                assert!(!advance(&mut detector, 2., accelerating));
                assert!(advance(&mut detector, 0.4, stopped));
            }
        }
    }
}

#[test]
fn acceleration_threshold_is_strict_and_spikes_do_not_accumulate() {
    let accel = |lead_accel| Step {
        lead_accel,
        ..at(10., 10., 16.)
    };
    let mut detector = safe();
    assert!(advance(&mut detector, 2., accel(1.)));
    for _ in 0..4 {
        assert!(advance(&mut detector, 0.4, accel(2.)));
        assert!(advance(&mut detector, 0.1, accel(1.)));
    }
}

#[test]
fn acceleration_release_restarts_after_interrupted_evidence() {
    let sample = Step {
        lead_accel: 2.,
        ..at(10., 10., 8.)
    };
    for interruption in [
        Step {
            valid: false,
            ..sample
        },
        Step {
            status: false,
            ..sample
        },
        Step {
            track: 43,
            ..sample
        },
        Step {
            lead_accel: f64::NAN,
            ..sample
        },
        Step {
            lead_speed: 0.,
            ..sample
        },
    ] {
        let mut detector = safe();
        assert!(advance(&mut detector, 0.4, sample));
        assert!(advance(&mut detector, 0.1, interruption));
        assert!(advance(&mut detector, 0.4, sample));
        assert!(!advance(&mut detector, 0.2, sample));
    }
}

#[test]
fn stopping_approach_keeps_safe_even_with_high_lead_acceleration() {
    let step = Step {
        lead_accel: 2.,
        ..at(20., 5., 8.)
    };
    assert!(advance(&mut DrivingModeDetector::default(), 2., step));
}

#[test]
fn sustained_flow_or_opening_gap_releases_safe() {
    for (ego, lead_speed, distance) in [(45., 45., 30.), (20., 30., 35.)] {
        let mut detector = safe();
        assert!(advance(&mut detector, 2., at(ego, lead_speed, distance)));
        assert!(!advance(&mut detector, 1.2, at(ego, lead_speed, distance)));
    }
}

#[test]
fn lead_change_resets_release_evidence_but_preserves_queue() {
    let mut detector = safe();
    for track in 0..5 {
        let step = Step {
            track,
            ..at(20., 30., 35.)
        };
        assert!(advance(&mut detector, 2., step));
    }
    let step = Step {
        track: 4,
        ..at(20., 30., 35.)
    };
    assert!(!advance(&mut detector, 2.2, step));
}

#[test]
fn brief_lead_loss_and_stopped_lead_loss_do_not_clear_queue() {
    let lost = |ego| Step {
        ego,
        status: false,
        ..Step::default()
    };
    let mut detector = safe();
    assert!(advance(&mut detector, 20., lost(0.)));
    assert!(advance(&mut detector, 2., lost(25.)));
    assert!(advance(&mut detector, 0.2, at(25., 25., 20.)));
    assert!(advance(&mut detector, 3., lost(25.)));
    assert!(!advance(&mut detector, 1.2, lost(25.)));
}

#[test]
fn stale_or_invalid_data_neither_enters_nor_releases_safe() {
    let mut detector = DrivingModeDetector::default();
    let invalid = Step {
        valid: false,
        ..Step::default()
    };
    assert!(!advance(&mut detector, 10., invalid));
    advance(&mut detector, 0.4, Step::default());
    let stale = Step {
        ego: 60.,
        status: false,
        valid: false,
        ..Step::default()
    };
    assert!(advance(&mut detector, 20., stale));
    assert!(advance(&mut detector, 20., at(60., 60., f64::NAN)));
    assert!(advance(&mut detector, 2., at(60., 60., 35.)));
    assert!(!advance(&mut detector, 1.2, at(60., 60., 35.)));
}

#[test]
fn invalid_ego_speed_and_large_time_gap_do_not_count_as_recovery() {
    let mut detector = safe();
    let no_speed = Step {
        ego: f64::NAN,
        status: false,
        ..Step::default()
    };
    assert!(advance(&mut detector, 10., no_speed));
    let gap = Step {
        ego: 60.,
        status: false,
        dt: 1.,
        ..Step::default()
    };
    assert!(advance(&mut detector, 10., gap));
}

#[test]
fn open_road_never_enters_safe() {
    let open = Step {
        ego: 80.,
        status: false,
        ..Step::default()
    };
    assert!(!advance(&mut DrivingModeDetector::default(), 60., open));
}

#[test]
fn braking_wave_resets_recovery_even_above_35_kph() {
    let braking = Step {
        lead_accel: -1.,
        ..at(45., 45., 35.)
    };
    let mut detector = safe();
    assert!(advance(&mut detector, 2., at(45., 45., 35.)));
    assert!(advance(&mut detector, 1., braking));
    assert!(advance(&mut detector, 2., at(45., 45., 35.)));
    assert!(!advance(&mut detector, 1.2, at(45., 45., 35.)));
}
