use super::*;
use crate::testing::{Folder, GROUP, SIZE, describe, run, stream, times};

const START: u64 = 5_000_000_000;

fn record(folder: &Folder, frames: &[Vec<u8>], at_us: impl Fn(usize) -> u64) -> Recording {
    let mut recording = Recording::new(folder.0.clone(), SIZE).unwrap();
    for (i, frame) in frames.iter().enumerate() {
        recording.add(frame, START + at_us(i)).unwrap();
    }
    recording
}

/// 고르지 않게 나간 화면. 한 장은 0.5초를 건너뛰었다.
fn uneven(i: usize) -> u64 {
    i as u64 * 50_000 + (i as u64 % 3) * 4_000 + if i > 30 { 500_000 } else { 0 }
}

#[test]
fn a_finished_file_plays_at_the_speed_of_the_screen() {
    let folder = Folder::new("speed");
    let frames = stream(&folder.0, 50);
    assert_eq!(frames.len(), 50);
    record(&folder, &frames, uneven).finish().unwrap();
    let [path] = &folder.videos()[..] else { panic!("파일은 하나다") };
    assert_eq!(describe(path), "h264 High 320 160 tv bt709 50");
    let found = times(path);
    assert_eq!(found.len(), 50);
    for (i, [at, _]) in found.iter().enumerate() {
        assert!((at - uneven(i) as f64 / 1e6).abs() < 1e-4, "{i}: {at}");
    }
    assert!(found.windows(2).all(|two| (two[0][0] + two[0][1] - two[1][0]).abs() < 1e-4));
    assert!((found[49][1] - 0.05).abs() < 1e-4);
}

#[test]
fn a_finished_file_has_one_plain_index_after_the_pictures() {
    let folder = Folder::new("index");
    record(&folder, &stream(&folder.0, 25), uneven).finish().unwrap();
    let bytes = fs::read(&folder.videos()[0]).unwrap();
    let (mut at, mut kinds) = (0, Vec::new());
    while at < bytes.len() {
        let size = u32::from_be_bytes(bytes[at..at + 4].try_into().unwrap()) as usize;
        kinds.push(String::from_utf8(bytes[at + 4..at + 8].to_vec()).unwrap());
        at += match size {
            1 => u64::from_be_bytes(bytes[at + 8..at + 16].try_into().unwrap()) as usize,
            size => size,
        };
    }
    assert_eq!((at, kinds), (bytes.len(), ["ftyp", "mdat", "moov"].map(String::from).to_vec()));
}

#[test]
fn a_file_cut_off_by_losing_power_still_plays() {
    let folder = Folder::new("power");
    let frames = stream(&folder.0, 50);
    // 마치지 않고 버린다. 다 모인 묶음 둘만 디스크에 있다.
    drop(record(&folder, &frames, uneven));
    let path = &folder.videos()[0];
    let found = times(path);
    assert_eq!(found.len(), GROUP * 2);
    assert!((found[39][0] - uneven(39) as f64 / 1e6).abs() < 1e-4);
    // 적다 만 조각이 뒤에 있어도 앞은 읽힌다.
    let whole = fs::read(path).unwrap();
    fs::write(path, &whole[..whole.len() - 100]).unwrap();
    let count =
        ["-v", "quiet", "-count_packets", "-show_entries", "stream=nb_read_packets", "-of", "csv=p=0"];
    let found = run("ffprobe", &[&count[..], &[path.to_str().unwrap()]].concat());
    let count: usize = String::from_utf8(found.stdout).unwrap().trim().parse().unwrap();
    assert!(count >= GROUP, "{count}");
}

#[test]
fn a_new_file_starts_every_minute_without_losing_a_picture() {
    let folder = Folder::new("minute");
    let frames = stream(&folder.0, GROUP * 3);
    let frames: Vec<_> = frames.iter().cycle().take(GROUP * 33).cloned().collect();
    record(&folder, &frames, |i| i as u64 * 100_000).finish().unwrap();
    // 같은 초에 만들어져도 앞의 것을 덮지 않는다.
    let found: Vec<_> = folder.videos().iter().map(|path| times(path)).collect();
    assert_eq!(found.iter().map(Vec::len).collect::<Vec<_>>(), [600, 60]);
    let [at, stayed] = found[0][599];
    assert!((at + stayed - 60.0).abs() < 1e-3 && found[1][0][0] == 0.0);
}

#[test]
fn pictures_before_the_first_whole_one_are_skipped() {
    let folder = Folder::new("first");
    let frames = stream(&folder.0, GROUP * 2);
    let mut recording = Recording::new(folder.0.clone(), SIZE).unwrap();
    let config = frames[0].clone();
    recording.add(&frames[3], START).unwrap();
    assert!(folder.videos().is_empty());
    recording.configure(&config);
    for (i, frame) in frames[5..].iter().enumerate() {
        recording.add(frame, START + i as u64 * 50_000).unwrap();
    }
    recording.finish().unwrap();
    assert_eq!(times(&folder.videos()[0]).len(), GROUP);
}

#[test]
fn times_that_do_not_move_forward_are_kept_apart() {
    let folder = Folder::new("still");
    record(&folder, &stream(&folder.0, 5), |i| [0, 50_000, 50_000, 40_000, 200_000][i]).finish().unwrap();
    let found = times(&folder.videos()[0]);
    assert!(found.windows(2).all(|two| two[1][0] > two[0][0]) && (found[4][0] - 0.2).abs() < 1e-3);
}
