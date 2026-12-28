//! 영상 읽기. ffmpeg 가 만든 회색 영상으로 본다.

use std::{path::Path, process::Command};

use replay::Video;

/// ffmpeg 가 없는 PC 에서는 건너뛴다.
fn gray_video(name: &str) -> Option<std::path::PathBuf> {
    let path = Path::new(env!("CARGO_TARGET_TMPDIR")).join(name);
    let made = Command::new("ffmpeg")
        .args(["-v", "error", "-y", "-f", "lavfi", "-i", "color=c=white:s=64x32:r=20:d=0.25"])
        .args(["-pix_fmt", "yuv420p"])
        .arg(&path)
        .status();
    match made {
        Ok(status) => {
            assert!(status.success());
            Some(path)
        }
        Err(error) => {
            println!("건너뜀: ffmpeg 를 실행할 수 없음 ({error})");
            None
        }
    }
}

#[test]
fn gives_every_scene_in_full_range() {
    let Some(path) = gray_video("white.mp4") else { return };
    let video = Video::open(&path).unwrap();
    assert_eq!(video.size(), (64, 32));
    let scenes: Vec<_> = video.map(Result::unwrap).collect();
    assert_eq!(scenes.len(), 5);
    assert_eq!((scenes[0].y.len(), scenes[0].uv.len()), (64 * 32, 64 * 16));
    // 영상의 흰색은 235 이고, 0 ~ 255 로 펴면 255 근처다.
    assert!(scenes[0].y.iter().all(|level| *level >= 252));
    assert!(scenes[0].uv.iter().all(|level| level.abs_diff(128) <= 2));
}

#[test]
fn can_stop_in_the_middle() {
    let Some(path) = gray_video("stop.mp4") else { return };
    let mut video = Video::open(&path).unwrap();
    assert!(video.next().unwrap().is_ok());
}

#[test]
fn missing_file_is_an_error() {
    assert!(Video::open("no-such-video.mp4").is_err());
}
