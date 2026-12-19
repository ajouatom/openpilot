use super::*;

const MS: u64 = 1_000_000;

fn packet(ms: u64, bus: u8, data: [u8; 8]) -> Packet {
    Packet {
        mono_time: ms * MS,
        frames: vec![Frame {
            address: BVM_ADDR,
            bus,
            data: data.to_vec(),
        }],
    }
}

fn left(sync: &mut ReverseSync, ms: u64, frame: u32) -> Option<Frame> {
    scheduled_view(Some(sync), ms * MS, frame, 0, (0, 10, 1), true)
}

#[test]
fn first_oem_after_periodic_send_does_not_double_send() {
    let mut sync = ReverseSync::default();
    assert!(left(&mut sync, 200, 20).is_some());
    sync.observe(&[packet(212, 0, NX4_IDLE)], 213 * MS, true);
    assert!(left(&mut sync, 214, 21).is_none());
    assert!(left(&mut sync, 400, 40).is_none());
    sync.observe(&[packet(412, 0, NX4_IDLE)], 413 * MS, true);
    assert!(left(&mut sync, 414, 41).is_some());
}

#[test]
fn periodic_view_waits_after_a_synchronized_reverse_request() {
    for (reverse, side) in [(false, 1), (true, 0)] {
        let mut sync = ReverseSync::default();
        sync.observe(&[packet(388, 0, NX4_IDLE)], 389 * MS, true);
        assert!(left(&mut sync, 390, 39).is_some());
        // Exiting reverse or switching off the reverse override must not
        // send the regular view just one controller tick later.
        for (ms, frame, sent) in [(400, 40, false), (600, 60, true)] {
            sync.observe(&[], ms * MS, reverse);
            let got = scheduled_view(Some(&mut sync), ms * MS, frame, 0, (2, 10, side), reverse);
            assert_eq!(got.map(|pkt| pkt.data[4]), sent.then_some(6));
        }
    }
}

#[test]
fn reverse_sync_accepts_exact_age_and_gap_limits() {
    let mut sync = ReverseSync::default();
    sync.observe(&[packet(100, 0, NX4_IDLE)], 101 * MS, true);
    assert!(left(&mut sync, 150, 15).is_some());
    sync.observe(&[packet(290, 0, NX4_IDLE)], 291 * MS, true);
    assert!(left(&mut sync, 299, 30).is_none());
    sync.observe(&[packet(300, 0, NX4_IDLE)], 300 * MS, true);
    assert!(left(&mut sync, 300, 31).is_some());
}

#[test]
fn fresh_idle_once_per_cycle_on_the_first_apply() {
    let mut sync = ReverseSync::for_car("HYUNDAI_TUCSON_4TH_GEN", 0).unwrap();
    sync.observe(&[packet(100, 0, NX4_IDLE)], 101 * MS, false);
    assert!(left(&mut sync, 288, 20).is_none());
    let idle = packet(300, 0, NX4_IDLE);
    sync.observe(std::slice::from_ref(&idle), 301 * MS, true);
    let sent = left(&mut sync, 302, 21).unwrap();
    assert_eq!((sent.address, sent.bus), (0x400, 0));
    assert_eq!(sent.data, [0, 0, 0, 0, 3, 0, 0, 0]);
    assert!(left(&mut sync, 303, 22).is_none());
    let echo = packet(309, 128, sent.data.try_into().unwrap());
    sync.observe(&[idle, echo, packet(310, 130, NX4_IDLE)], 311 * MS, true);
    assert!(left(&mut sync, 312, 23).is_none());
    sync.observe(&[packet(500, 0, NX4_IDLE)], 501 * MS, true);
    let right = scheduled_view(Some(&mut sync), 502 * MS, 41, 0, (4, 10, 2), true).unwrap();
    assert_eq!(right.data, [0, 0, 0, 0, 6, 0, 0, 0]);
}

#[test]
fn stock_screen_wins_over_idle_and_out_of_order_samples() {
    let mut sync = ReverseSync::default();
    let active = [0, 0, 0, 0x70, 3, 0, 0, 0];
    for batch in [
        vec![packet(200, 0, NX4_IDLE), packet(200, 0, active)],
        vec![packet(400, 0, active), packet(400, 0, NX4_IDLE)],
        vec![packet(600, 0, active), packet(599, 0, NX4_IDLE)],
    ] {
        let now = batch[0].mono_time + MS;
        sync.observe(&batch, now, true);
        assert!(left(&mut sync, now / MS, 20).is_none());
    }
    // No free-running requests during a dropout, even after a long gap.
    assert!(left(&mut sync, 4000, 400).is_none());
    sync.observe(&[packet(4100, 0, NX4_IDLE)], 4101 * MS, true);
    assert!(left(&mut sync, 4102, 411).is_some());
    assert!(left(&mut sync, 6000, 600).is_none());
}

#[test]
fn invalid_sources_stale_samples_and_gear_changes_do_not_rearm() {
    let mut sync = ReverseSync::default();
    sync.observe(&[packet(100, 0, NX4_IDLE)], 101 * MS, true);
    sync.observe(&[], 102 * MS, false);
    sync.observe(&[packet(101, 0, NX4_IDLE)], 103 * MS, true);
    assert!(left(&mut sync, 104, 20).is_none());
    let mut short = packet(300, 0, NX4_IDLE);
    short.frames[0].data.pop();
    let mut other = packet(301, 0, NX4_IDLE);
    other.frames[0].address += 1;
    sync.observe(
        &[
            short,
            other,
            packet(302, 2, NX4_IDLE),
            packet(303, 128, NX4_IDLE),
            packet(304, 130, NX4_IDLE),
            packet(900, 0, NX4_IDLE),
        ],
        305 * MS,
        true,
    );
    assert!(left(&mut sync, 306, 40).is_none());
    sync.observe(&[packet(500, 0, NX4_IDLE)], 501 * MS, true);
    assert!(left(&mut sync, 551, 60).is_none());
    sync.observe(&[packet(700, 0, NX4_IDLE)], 701 * MS, true);
    assert!(left(&mut sync, 699, 80).is_none());
    assert!(left(&mut sync, 702, 81).is_none());
    sync.observe(&[packet(900, 0, NX4_IDLE)], 901 * MS, true);
    assert!(left(&mut sync, 902, 91).is_some());
}

#[test]
fn only_nx4_reverse_with_an_oem_sender_changes_schedule() {
    assert!(ReverseSync::for_car("KIA_EV4", 0).is_none());
    assert!(ReverseSync::for_car("HYUNDAI_TUCSON_4TH_GEN", 1).is_none());
    assert!(ReverseSync::for_car("HYUNDAI_TUCSON_4TH_GEN", 4).is_none());
    let mut sync = ReverseSync::default();
    for f in 0..100 {
        assert_eq!(left(&mut sync, u64::from(f) * 10, f).is_some(), f % 20 == 0);
    }
    sync.observe(&[packet(1100, 0, NX4_IDLE)], 1101 * MS, true);
    assert!(scheduled_view(Some(&mut sync), 1102 * MS, 110, 0, (0, 10, 0), true).is_none());
    assert!(left(&mut sync, 1103, 111).is_none());
    for f in 120..200 {
        let now = u64::from(f) * 10 * MS;
        let got = scheduled_view(Some(&mut sync), now, f, 0, (4, 2, 1), false);
        assert_eq!(
            got.map(|pkt| pkt.data),
            view_frame(f, 0, 4, 2, 1, false).map(|pkt| pkt.data)
        );
    }
}

// Point TUCSON_BVM_TIMELINE at the local timeline.tsv beside 15.zst..19.zst.
// The TSV only lists BVM traffic. The rlogs supply the actual CAN batches
// and every sendcan slot, including ticks with no previous BVM request.
#[test]
#[ignore = "requires local NX4 timeline and rlogs"]
fn replay_tucson_bvm_2142() -> Result<(), Box<dyn std::error::Error>> {
    use openpilot_cereal::{car_capnp::car_state::GearShifter, log_capnp::event};
    use std::{env, fs, io::BufReader, path::PathBuf};

    let timeline =
        PathBuf::from(env::var_os("TUCSON_BVM_TIMELINE").expect("set TUCSON_BVM_TIMELINE"));
    let baseline = fs::read_to_string(&timeline)?;
    let old = baseline
        .lines()
        .filter(|s| s.ends_with("\tsendcan\treverse\t0\t0000000003000000"))
        .count();
    assert_eq!(old, 339);
    let mut packets = Vec::new();
    let mut states = Vec::new();
    let mut slots = Vec::new();
    for segment in 15..=19 {
        let file = fs::File::open(timeline.with_file_name(format!("{segment}.zst")))?;
        let mut input = BufReader::new(zstd::stream::read::Decoder::new(file)?);
        while let Some(msg) = capnp::serialize::try_read_message(&mut input, Default::default())? {
            let event = msg.get_root::<event::Reader<'_>>()?;
            let stamp = event.get_log_mono_time();
            match event.which() {
                Ok(event::Can(Ok(can))) => {
                    let mut frames = Vec::new();
                    for f in can {
                        if f.get_address() == BVM_ADDR {
                            frames.push(Frame {
                                address: f.get_address(),
                                bus: f.get_src(),
                                data: f.get_dat()?.to_vec(),
                            });
                        }
                    }
                    if !frames.is_empty() {
                        packets.push(Packet {
                            mono_time: stamp,
                            frames,
                        });
                    }
                }
                Ok(event::CarState(Ok(cs))) => {
                    let radar = cs.get_radar_input()?;
                    states.push((
                        stamp,
                        radar.get_receive_mono_time(),
                        radar.get_last_can_mono_time(),
                        cs.get_gear_shifter()? == GearShifter::Reverse,
                    ));
                }
                Ok(event::Sendcan(Ok(_))) => slots.push(stamp),
                _ => {}
            }
        }
    }
    packets.sort_by_key(|p| p.mono_time);
    states.sort_unstable();
    slots.sort_unstable();
    let mut sync = ReverseSync::default();
    let mut consumed = 0;
    let mut was_reverse = false;
    let mut counts = Vec::new();
    let mut recent_delays = Vec::new();
    for (frame, (published, received, last_can, reverse)) in states.into_iter().enumerate() {
        if reverse && !was_reverse {
            counts.push(0_usize);
        }
        was_reverse = reverse;
        let n = packets[consumed..].partition_point(|p| p.mono_time <= last_can);
        let batch = &packets[consumed..consumed + n];
        consumed += n;
        sync.observe(batch, received, reverse);
        // Queues cross segment boundaries. Pair by time, never by row index.
        let next = slots.partition_point(|&at| at < published);
        let Some(&slot) = slots.get(next) else {
            assert!(!reverse);
            break;
        };
        let expected = batch
            .iter()
            .find(|p| reverse && p.frames.iter().any(|f| f.bus == 0 && f.data == NX4_IDLE));
        let sent = scheduled_view(
            Some(&mut sync),
            slot,
            frame.try_into()?,
            0,
            (0, 10, 1),
            reverse,
        );
        assert_eq!(
            sent.is_some(),
            expected.is_some(),
            "carState {published}, slot {slot}"
        );
        if let (Some(pkt), Some(oem)) = (sent, expected) {
            assert_eq!((pkt.address, pkt.bus), (0x400, 0));
            assert_eq!(pkt.data, [0, 0, 0, 0, 3, 0, 0, 0]);
            *counts.last_mut().unwrap() += 1;
            // Last two reverse intervals at 21:40:34 and 21:40:55.
            if counts.len() >= 5 {
                recent_delays.push(slot - oem.mono_time);
            }
        }
    }
    // The TSV labels by file order. Two extra idle frames are in reverse
    // when aligned with the actual carState input batches.
    assert_eq!(counts.iter().sum::<usize>(), 341);
    assert_eq!(&counts[4..], &[99, 22]);
    recent_delays.sort_unstable();
    let delays_ms = [0, recent_delays.len() / 2, recent_delays.len() - 1]
        .map(|i| recent_delays[i] as f64 / MS as f64);
    eprintln!("old={old}, replay={counts:?}, last two OEM to sendcan slots (min/median/max ms)={delays_ms:.3?}");
    Ok(())
}

#[test]
fn idle_is_byte_4_so_another_idle_layout_still_syncs() {
    let mut sync = ReverseSync::default();
    let idle = [0, 0, 0, 0x30, 0, 0, 0x11, 0];
    sync.observe(&[packet(200, 0, idle)], 201 * MS, true);
    assert_eq!(left(&mut sync, 202, 20).map(|sent| sent.data[4]), Some(3));
    let screen = [0, 0, 0, 0x30, 6, 0, 0x11, 0];
    sync.observe(&[packet(400, 0, screen)], 401 * MS, true);
    assert!(left(&mut sync, 402, 40).is_none());
}

#[test]
fn schedules_on_the_can_clock_when_card_monotonic_lags_boottime() {
    // BOOTTIME runs ahead of MONOTONIC by the time spent suspended. The
    // sync must compare CAN timestamps only with CAN timestamps.
    const SUSPENDED_MS: u64 = 5_000;
    let mut sync = ReverseSync::for_car("HYUNDAI_TUCSON_4TH_GEN", 0).unwrap();
    sync.observe_packets(&[packet(SUSPENDED_MS + 200, 0, NX4_IDLE)], true);
    let now = sync.clock();
    assert_eq!(now, (SUSPENDED_MS + 200) * MS);
    let sent = scheduled_view(Some(&mut sync), now, 20, 0, (0, 10, 1), true);
    assert_eq!(sent.map(|frame| frame.data[4]), Some(3));
    // A batch with no packets keeps the clock; the next idle frame re-arms.
    sync.observe_packets(&[], true);
    assert_eq!(sync.clock(), now);
    sync.observe_packets(&[packet(SUSPENDED_MS + 400, 0, NX4_IDLE)], true);
    let now = sync.clock();
    let next = scheduled_view(Some(&mut sync), now, 40, 0, (0, 10, 1), true);
    assert!(next.is_some());
}
