//! Ports opendbc `test_carrot_sync.py`.
use super::*;

const N: i64 = 10_000 * MS;
const WHEEL: [u8; 8] = [0x29, 0x55, 0, 0xc0, 0, 0, 0, 0];
const UI: [u8; 3] = [0x08, 0x10, 0x2d];

fn frame(address: u32, data: &[u8], bus: u8) -> Frame {
    Frame {
        address,
        data: data.to_vec(),
        bus,
    }
}
fn feedback(speed: u8, counter: u8) -> Frame {
    let data = [0x20 | counter, speed, 1, 0, 0, 0, 0];
    let sum = data.iter().fold(0x88u8, |s, b| s.wrapping_add(*b));
    frame(0x286, &[&[sum], &data[..]].concat(), 0)
}
fn at(stamp: i64, frames: Vec<Frame>) -> Packet {
    Packet {
        mono_time: stamp as u64,
        frames,
    }
}
fn ready() -> SpeedSync {
    let mut sync = SpeedSync::default();
    let frames = vec![
        frame(0x3c2, &WHEEL, 1),
        frame(0x213, &UI, 1),
        feedback(80, 1),
    ];
    sync.observe(&[at(N, frames)]);
    sync
}
fn press(ticks: i32) -> Press {
    Press {
        ticks,
        active: true,
        metric: true,
        minimum: 30.,
        maximum: 140.,
    }
}

#[test]
fn a_press_is_sent_released_and_confirmed_by_the_car() {
    for (ticks, step) in [(1, 1), (-1, 3), (5, 2), (-5, 4)] {
        let mut sync = ready();
        sync.submit(&press(ticks), N);
        // Not beside the screen's own message.
        assert!(sync.update(true, false, N).is_none());
        let sent = sync.update(true, false, N + 30 * MS).unwrap();
        assert_eq!((sent.address, sent.bus, sent.data[0] & 7), (0x213, 1, step));
        assert_eq!(
            sent.data[2],
            sent.data[0].wrapping_add(sent.data[1]).wrapping_add(21)
        );
        let release = sync.update(true, false, N + 40 * MS).unwrap();
        assert_eq!(release.data[0] & 7, 0);
        sync.observe(&[at(N + 100 * MS, vec![feedback(81, 2)])]);
        assert_eq!(sync.status, "DI changed: 81 km/h");
        assert!(!sync.waits() && sync.update(true, false, N + 100 * MS).is_none());
    }
}

#[test]
fn an_interruption_or_the_drivers_wheel_drops_the_press() {
    let mut sync = ready();
    sync.submit(&press(1), N);
    assert!(sync.update(false, true, N + 30 * MS).is_none());
    assert_eq!(sync.status, "driver override");
    assert!(sync.update(true, false, N + 40 * MS).is_none() && !sync.waits());

    let mut sync = ready();
    sync.submit(&press(-1), N);
    let turned = [0x29, 0x55, 0, 0xc1, 0, 0, 0, 0];
    sync.observe(&[at(N + MS, vec![frame(0x3c2, &turned, 1)])]);
    assert!(sync.update(true, false, N + 30 * MS).is_none() && !sync.waits());
    assert_eq!(sync.status, "wheel busy/invalid");
}

#[test]
fn a_screen_that_does_not_answer_is_followed_by_the_wheel_once() {
    let mut sync = ready();
    sync.submit(&press(-1), N);
    assert_eq!(
        sync.update(true, false, N + 30 * MS).unwrap().address,
        0x213
    );
    sync.update(true, false, N + 40 * MS);
    for i in 1..12 {
        let now = N + i * 100 * MS;
        let frames = vec![feedback(80, i as u8 + 1), frame(0x3c2, &WHEEL, 1)];
        sync.observe(&[at(now, frames)]);
        let sent = sync.update(true, false, now);
        if i < 11 {
            assert!(sent.is_none());
        } else {
            let wheel = [0x29, 0x55, 0, 0xff, 0, 0, 0, 0];
            assert_eq!(sent.unwrap().data, wheel);
        }
    }
    assert_eq!(sync.status, "wheel fallback: waiting for DI");
}

#[test]
fn a_press_that_cannot_be_asked_says_why() {
    let mut sync = ready();
    let other_units = Press {
        metric: false,
        ..press(1)
    };
    sync.submit(&other_units, N);
    assert_eq!(sync.status, "units mismatch");
    let off = Press {
        active: false,
        ..press(1)
    };
    sync.submit(&off, N);
    assert_eq!(sync.status, "longitudinal inactive/invalid");
    let low = Press {
        maximum: 80.,
        ..press(1)
    };
    sync.submit(&low, N);
    assert_eq!(sync.status, "speed out of range");
    sync.submit(&press(1), N + 251 * MS);
    assert_eq!(sync.status, "no fresh DI");
    assert!(!sync.waits());
}
