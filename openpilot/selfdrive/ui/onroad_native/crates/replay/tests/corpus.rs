//! 실제 주행 기록을 모두 읽어 본다. 기록은 저장소에 넣지 않으므로 `CARROT_REPLAY_DIR` 이 있을 때만 돈다.

use std::{env, fs, path::PathBuf};

use replay::Recording;

fn recordings() -> Vec<PathBuf> {
    let Some(folder) = env::var_os("CARROT_REPLAY_DIR") else { return Vec::new() };
    let entries = fs::read_dir(&folder).unwrap();
    let mut files: Vec<_> = entries.map(|entry| entry.unwrap().path().join("replay.json")).collect();
    files.retain(|file| file.is_file());
    files.sort();
    assert!(!files.is_empty(), "CARROT_REPLAY_DIR 에 기록이 없음");
    files
}

#[test]
fn every_recording_reads_with_sane_values() {
    let files = recordings();
    if files.is_empty() {
        println!("건너뜀: CARROT_REPLAY_DIR 이 없음");
        return;
    }
    // 경로에는 주행 id 가 있어 출력하지 않는다.
    for (index, file) in files.iter().enumerate() {
        let Ok(recording) = Recording::load(file) else { panic!("{index}번 기록을 읽지 못함") };
        let frames = &recording.frames;
        let share = |has: fn(&model::UiSnapshot) -> bool| {
            frames.iter().filter(|frame| has(&frame.snapshot)).count() as f64 / frames.len() as f64
        };
        let with_path = share(|snapshot| snapshot.road.path.len() > 1);
        let with_lead = share(|snapshot| snapshot.road.lead.is_some());
        let calibrated = share(|snapshot| snapshot.road.calibration.rpy.is_some());
        let speeds = || frames.iter().map(|frame| frame.snapshot.car.speed_kph);
        let fastest = speeds().fold(0.0, f32::max);
        println!(
            "{index:2}: {} 프레임, {} Hz, 최고 {fastest} km/h, 경로 {with_path:.3}, 앞차 {with_lead:.3}, 보정 {calibrated:.3}",
            frames.len(),
            recording.fps,
        );
        assert!(frames.windows(2).all(|pair| pair[0].time < pair[1].time));
        assert!(speeds().all(|speed| (0.0..250.0).contains(&speed)));
        assert!(frames.iter().all(|frame| frame.snapshot.car.v_ego_mps >= 0.0));
        // 시동 직후 기록은 모델이 뜨기 전 몇 초 동안 경로가 없다.
        assert!(with_path > 0.9 && calibrated > 0.99);
    }
}
