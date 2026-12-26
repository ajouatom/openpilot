use std::fs::File;
use std::os::fd::AsFd;

use super::testing::{CONFIG, DELTA, KEY, bench, open};
use super::*;

const C3: Layout = Layout { width: 1928, height: 1208, stride: 2048, uv_offset: 2048 * 1216, len: 0 };
const C4: Layout = Layout { width: 1344, height: 760, stride: 1408, uv_offset: 1408 * 768, len: 0 };

fn feed(press: &mut Press, number: u32, layout: Layout, eye: Eye) -> io::Result<()> {
    let file = File::open("/dev/null").unwrap();
    let picture = Picture { fd: file.as_fd(), memory: &[] };
    press.feed(layout, picture, Shown { number, eye, end_ns: 0 })
}

/// 나온 장면들의 번호와 혼자 풀리는지. 새 형식은 크기로 적는다.
fn take(press: &mut Press) -> Vec<(u32, bool)> {
    let mut out = Vec::new();
    press
        .take(|pressed| match pressed {
            Pressed::Format { size, config } => {
                assert_eq!(config, CONFIG);
                out.push((size[0], false));
            }
            Pressed::Picture { shown, key, unit } => {
                assert_eq!(unit, if key { KEY } else { DELTA });
                out.push((shown.number, key));
            }
        })
        .unwrap();
    out
}

fn press(number: u32, press: &mut Press) -> Vec<(u32, bool)> {
    feed(press, number, C3, Eye::Road).unwrap();
    take(press)
}

#[test]
fn a_picture_comes_out_with_its_number_and_key_pictures_come_when_asked() {
    let mut one = Press::new(open);
    assert_eq!(press(7, &mut one), [(964, false), (7, true)]);
    assert_eq!(press(8, &mut one), [(8, false)]);
    one.want_key();
    assert_eq!(press(9, &mut one), [(9, true)]);
    feed(&mut one, 10, C3, Eye::Wide).unwrap();
    assert_eq!(take(&mut one), [(10, true)], "카메라가 바뀌면 혼자 풀린다");
    assert!(!one.busy() && one.knows(Eye::Road) && one.knows(Eye::Wide));
    let plan = bench(|bench| bench.opened.clone());
    assert_eq!(plan.len(), 1);
    assert_eq!((plan[0].out_width, plan[0].out_height, plan[0].key_every), (964, 604, 40));
}

#[test]
fn a_new_size_opens_a_new_encoder() {
    let mut one = Press::new(open);
    press(1, &mut one);
    feed(&mut one, 2, C4, Eye::Road).unwrap();
    assert_eq!(take(&mut one), [(1008, false), (2, true)]);
    assert_eq!(bench(|bench| (bench.closed, bench.opened[1].out_height)), (1, 570));
}

#[test]
fn a_busy_chip_never_holds_more_than_a_few_pictures() {
    let mut one = Press::new(open);
    press(1, &mut one);
    bench(|bench| bench.hold = true);
    for number in 2..8 {
        feed(&mut one, number, C3, Eye::Road).unwrap();
        assert!(take(&mut one).is_empty());
    }
    assert!(one.busy() && one.knows(Eye::Road) && !one.knows(Eye::Wide));
    bench(|bench| bench.hold = false);
    assert_eq!(take(&mut one), [(2, false), (3, false), (4, false)]);
}

#[test]
fn a_picture_the_chip_skipped_does_not_shift_the_others() {
    let mut one = Press::new(open);
    press(1, &mut one);
    bench(|bench| bench.skip = 1);
    assert!(press(2, &mut one).is_empty());
    assert_eq!(press(3, &mut one), [(3, false)]);
}

#[test]
fn a_broken_encoder_opens_again_after_a_pause() {
    let mut one = Press::new(open);
    press(1, &mut one);
    bench(|bench| bench.fail = true);
    feed(&mut one, 2, C3, Eye::Road).unwrap();
    assert!(one.take(|_| panic!("오류 뒤에 장면이 나왔다")).is_err());
    assert!(!one.is_open() && !one.busy());
    feed(&mut one, 3, C3, Eye::Road).unwrap();
    assert!(!one.is_open(), "사이를 둔다");
    one.retry_at = Instant::now();
    assert_eq!(press(4, &mut one), [(4, true)], "형식이 같으면 다시 알리지 않는다");
}

#[test]
fn pauses_grow_while_the_encoder_refuses() {
    let mut one = Press::new(open);
    bench(|bench| bench.refuse = true);
    let mut pauses = Vec::new();
    for number in 0..7 {
        one.retry_at = Instant::now();
        assert!(feed(&mut one, number, C3, Eye::Road).is_err());
        pauses.push(one.retry_at.duration_since(Instant::now()).as_secs_f32().ceil() as u32);
    }
    assert_eq!(pauses, [1, 2, 4, 8, 16, 30, 30]);
}

#[test]
fn a_stuck_chip_lets_go_of_the_camera_before_its_buffers_come_round() {
    let mut one = Press::new(open);
    press(1, &mut one);
    bench(|bench| bench.hold = true);
    feed(&mut one, 2, C3, Eye::Road).unwrap();
    assert!(one.take(|_| ()).is_ok());
    std::thread::sleep(STUCK_AFTER);
    assert_eq!(one.take(|_| ()).unwrap_err().kind(), io::ErrorKind::TimedOut);
    assert_eq!(bench(|bench| bench.closed), 1);
}

#[test]
fn the_bitrate_changes_without_a_new_encoder() {
    let mut one = Press::new(open);
    press(1, &mut one);
    for wanted in [800_000, 800_000, 1, u32::MAX] {
        one.set_bitrate(wanted);
    }
    assert_eq!(bench(|bench| bench.bitrates.clone()), [800_000, 300_000, 5_000_000]);
    assert_eq!(press(2, &mut one), [(2, false)]);
}
