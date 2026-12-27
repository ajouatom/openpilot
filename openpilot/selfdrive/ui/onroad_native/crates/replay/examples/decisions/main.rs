//! 새 C3 화면으로 메시지 기록 하나를 20 Hz 로 돌리고, 프레임마다 보여준 값을 JSON Lines 로 적는다.
//!
//! ```text
//! decisions <rlog> <나갈 파일> <설정.json> <임시 폴더>
//! ```
//!
//! 기존 UI 쪽 도구(`carrot-device-ui-workspace/tools/legacy_compare`)와 프레임 나누기·설정·이름이 같다.

#![forbid(unsafe_code)]

mod files;
mod sight;
mod values;

use std::env;
use std::fs::{self, File};
use std::io::{BufWriter, Write};
use std::path::{Path, PathBuf};

use files::Files;
use ingest::rlog::{Events, LoggedEvent};
use ingest::{Service, SnapshotBuilder};
use replay::Result;
use serde_json::json;
use sight::Sight;
use values::Reader;

const FRAME_NS: u64 = 50_000_000;

fn main() -> Result<()> {
    let args: Vec<PathBuf> = env::args_os().skip(1).map(PathBuf::from).collect();
    let [log, out, settings, folder] = args.as_slice() else {
        return Err("decisions <rlog> <나갈 파일> <설정.json> <임시 폴더>".into());
    };
    let bytes = fs::read(log)?;
    let mut events: Vec<LoggedEvent<'_>> = Events::new(&bytes).map_while(|event| event.ok()).collect();
    events.sort_by_key(|event| event.logged_ns);
    let files = Files::open(&log.with_extension("files.json"), settings, folder)?;
    run(&events, files, &mut BufWriter::new(File::create(out)?))
}

/// 서비스마다 그 프레임의 가장 새 메시지 하나만 넣는다. 기기의 구독과 기존 UI 가 모두 그렇다.
fn run(events: &[LoggedEvent<'_>], mut files: Files, out: &mut impl Write) -> Result<()> {
    let first = events.iter().find(|event| event.service == Some(Service::CarState));
    let mut now = first.ok_or("carState 가 없는 기록입니다")?.logged_ns;
    let end = events.last().map_or(now, |event| event.logged_ns);
    let fonts = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../assets/fonts/PretendardVariable.ttf");
    let mut reader = Reader::new(Sight::new(fs::read(fonts)?)?);
    let mut builder = SnapshotBuilder::new();
    let mut waiting = events.iter().peekable();
    let mut index = 0;
    while now < end {
        now += FRAME_NS;
        let mut latest: Vec<(Service, &LoggedEvent<'_>)> = Vec::new();
        while let Some(event) = waiting.next_if(|event| event.logged_ns < now) {
            let Some(service) = event.service else { continue };
            latest.retain(|(known, _)| *known != service);
            latest.push((service, event));
        }
        for (service, event) in latest {
            // 읽지 못한 메시지는 기기에서도 받지 않은 것이 된다.
            drop(builder.apply(service, event.bytes, now));
        }
        files.follow(now, builder.inputs_mut())?;
        let mut line = reader.read(builder.snapshot(now), now as f64 / 1e9);
        line.insert("frame".into(), json!(index));
        writeln!(out, "{}", serde_json::Value::Object(line))?;
        index += 1;
    }
    Ok(())
}
