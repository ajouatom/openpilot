//! Ports opendbc `test_carrot_sync.py`.
use super::*;
use openpilot_can::Frame;

const N: i64 = 10_000_000_000;
const STEP: i64 = 100_000_000;

/// The gestures of one frame every 0.1 s.
fn run(mut g: Gestures, address: u32, frames: &[Vec<u8>], engaged_at: usize) -> Vec<(i8, Action)> {
    let mut found = Vec::new();
    for (i, data) in frames.iter().enumerate() {
        let stamp = N + i as i64 * STEP;
        let packet = Packet {
            mono_time: stamp as u64,
            frames: vec![Frame {
                address,
                data: data.clone(),
                bus: 1,
            }],
        };
        found.extend(
            g.observe(&[packet], stamp, i >= engaged_at)
                .map(|g| (g.side, g.action)),
        );
    }
    found
}
fn wheel(position: u8) -> Vec<u8> {
    vec![0x29, position, 0, 0xc0, 0, 0, 0, 0]
}

#[test]
fn each_way_of_the_wheel_has_its_own_tap_and_hold() {
    for (pressed, count, expected) in [
        (0x56, 2, Some((-1, Action::Lane))),
        (0x59, 1, Some((1, Action::Gap))),
        (0x56, 8, None),
        (0x59, 8, Some((1, Action::CarrotCruise))),
        (0x56, 6, None),
    ] {
        let g = Gestures::new([1, 0, 1, 2, 1, 4, 0, 0]).unwrap();
        let mut frames = vec![wheel(0x55)];
        frames.extend(vec![wheel(pressed); count]);
        frames.push(wheel(0x55));
        let found = run(g, 0x3c2, &frames, 0);
        assert_eq!(found, Vec::from_iter(expected), "{pressed:#x} {count}");
    }
}

#[test]
fn a_lever_tap_needs_cruise_before_it_and_counts_its_deepest_detent() {
    use Action::{AlwaysLateral, CarrotCruise, Gap};
    for (positions, engaged_at, expected) in [
        (vec![3], 0, Some((1, Gap))),
        (vec![3, 4, 3], 0, Some((2, CarrotCruise))),
        (vec![4], 5, None),
        (vec![3; 8], 0, Some((1, AlwaysLateral))),
        (vec![3, 4, 3, 3, 3, 3, 3, 3], 0, None),
        (vec![3, 1], 0, None),
    ] {
        let g = Gestures::new([0, 1, 0, 0, 0, 0, 1, 2]).unwrap();
        let frames: Vec<_> = [vec![0; 6], positions.clone(), vec![0]]
            .concat()
            .iter()
            .enumerate()
            .map(|(i, position)| vec![0, position << 4 | i as u8, 0])
            .collect();
        let found = run(g, 0x229, &frames, engaged_at);
        assert_eq!(found, Vec::from_iter(expected), "{positions:?}");
    }
}

#[test]
fn what_is_held_at_the_start_or_lost_on_the_way_fires_nothing() {
    let g = || Gestures::new([1, 0, 1, 1, 0, 0, 0, 0]).unwrap();
    assert_eq!(run(g(), 0x3c2, &vec![wheel(0x56); 12], 0), []);
    let broken = [0x55, 0x56, 0x59, 0x55].map(wheel);
    assert_eq!(run(g(), 0x3c2, &broken, 0), []);
    assert!(Gestures::new([0; 8]).is_none());
}
