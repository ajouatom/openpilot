//! 실제 기록을 흘려 만든 값과 추출기가 뽑아 둔 값을 필드마다 견준다.
//!
//! `CARROT_RLOG_DIR` 아래 폴더마다 압축을 푼 `rlog`와 `replay.json`이 있을 때만 돈다.
//! 기록의 값은 어디에도 찍지 않는다. 필드 이름과 일치율만 찍는다.

mod fields;

use std::fs;
use std::path::{Path, PathBuf};

use fields::{FIELDS, Tally};
use ingest::rlog::{Events, LoggedEvent};
use ingest::{Service, SnapshotBuilder};
use serde_json::Value;

const FRAME_NS: u64 = 50_000_000;
/// 추출기는 첫 1초 남짓을 나중 값으로 채워 넣는다. 기기에는 없는 일이라 견주지 않는다.
const SKIP_FRAMES: usize = 40;

#[test]
fn matches_the_extracted_replays() {
    let Some(dir) = std::env::var_os("CARROT_RLOG_DIR") else { return };
    let mut total = Tally::default();
    for segment in segments(Path::new(&dir)) {
        total.merge(&compare(&segment));
    }
    total.print();
    let failed = total.below_floor();
    assert!(failed.is_empty(), "일치율이 정해 둔 값보다 낮다: {failed:?}");
}

fn segments(dir: &Path) -> Vec<PathBuf> {
    let mut found: Vec<_> = fs::read_dir(dir)
        .expect("기록 폴더")
        .map(|entry| entry.expect("폴더 항목").path())
        .filter(|path| path.join("rlog").is_file() && path.join("replay.json").is_file())
        .collect();
    found.sort();
    assert!(!found.is_empty(), "견줄 기록이 없다");
    found
}

fn compare(segment: &Path) -> Tally {
    let log = fs::read(segment.join("rlog")).expect("rlog");
    let replay: Value =
        serde_json::from_slice(&fs::read(segment.join("replay.json")).expect("replay.json")).expect("JSON");
    let frames = replay["frames"].as_array().expect("frames");
    let mut events: Vec<LoggedEvent> = Events::new(&log).map_while(Result::ok).collect();
    events.sort_by_key(|event| event.logged_ns);
    let start = first_car_state(&events);

    let mut builder = SnapshotBuilder::new();
    let inputs = builder.inputs_mut();
    inputs.files.settings.show_radar_info = 1;
    inputs.files.settings.obd_paired = true;
    inputs.files.always_on_monitor = true;
    inputs.files.signal_light.wanted = true;

    let mut tally = Tally::default();
    let mut waiting = events.iter().peekable();
    for (k, expected) in frames.iter().enumerate() {
        let now = start + (k as u64 + 1) * FRAME_NS;
        while let Some(event) = waiting.next_if(|event| event.logged_ns < now) {
            if let Some(service) = event.service {
                builder.apply(service, event.bytes, event.logged_ns).expect("기록의 메시지");
            }
        }
        let snapshot = builder.snapshot(now);
        if k >= SKIP_FRAMES {
            for (i, field) in FIELDS.iter().enumerate() {
                tally.add(i, (field.same)(snapshot, expected));
            }
        }
    }
    tally
}

fn first_car_state(events: &[LoggedEvent]) -> u64 {
    let first = events.iter().find(|event| event.service == Some(Service::CarState));
    first.expect("carState 가 있는 기록").logged_ns
}
