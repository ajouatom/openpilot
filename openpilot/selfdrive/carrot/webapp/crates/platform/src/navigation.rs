//! The nav-model preview is produced in shared memory, separately from Carrot Navi video.
use crate::{Directory, ReadError};
use rustix::fs::{Mode, OFlags, openat};
use std::{
    os::unix::fs::MetadataExt,
    path::Path,
    time::{Duration, SystemTime},
};

const IMAGE: &str = "carrot_nav_map.png";
const STATUS: &str = "carrot_nav_status.json";
const DEMAND: &str = "carrot_nav_web";
// Keep the same lifetime as selfdrive/navigation/preview.py.
const MAX_AGE: Duration = Duration::from_secs(2);
const MAX_BYTES: u64 = 1024 * 1024;

pub enum Preview {
    Ready(Vec<u8>),
    Pending(&'static str),
}

// mapsd renders while this marker is fresh. Never truncate an existing file.
fn request_frame(dir: &Directory) -> Result<(), ReadError> {
    match openat(
        &dir.0,
        DEMAND,
        OFlags::CREATE | OFlags::EXCL | OFlags::WRONLY | OFlags::CLOEXEC | OFlags::NOFOLLOW,
        Mode::RUSR | Mode::WUSR,
    ) {
        Ok(_) => Ok(()),
        Err(rustix::io::Errno::EXIST) => {
            let (marker, _) = dir.open_regular(DEMAND)?;
            Ok(marker.set_modified(SystemTime::now())?)
        }
        Err(error) => Err(error.into()),
    }
}

fn fresh(modified: SystemTime) -> bool {
    modified.elapsed().is_ok_and(|age| age < MAX_AGE)
}

pub fn preview(shared: &Path, onroad: bool) -> Result<Preview, ReadError> {
    let dir = Directory::open(shared)?;
    request_frame(&dir)?;
    let (image, frame) = match dir.read_with_metadata(IMAGE, MAX_BYTES) {
        Err(ReadError::MissingFile) => {
            return Ok(Preview::Pending(if onroad { "waiting" } else { "offroad" }));
        }
        other => other?,
    };
    if !fresh(frame.modified()?) {
        return Ok(Preview::Pending(if onroad { "stale" } else { "offroad" }));
    }
    let (status, metadata) = match dir.read_with_metadata(STATUS, 4096) {
        Err(ReadError::MissingFile) => return Ok(Preview::Pending("waiting")),
        other => other?,
    };
    if !fresh(metadata.modified()?) {
        return Ok(Preview::Pending("stale"));
    }
    // preview.py replaces the image first, then its status. Skip a torn pair.
    if metadata.modified()? < frame.modified()? || dir.open_regular(IMAGE)?.1.ino() != frame.ino() {
        return Ok(Preview::Pending("waiting"));
    }
    #[derive(serde::Deserialize)]
    #[serde(rename_all = "snake_case")]
    enum Reason {
        Ready,
        Route,
        Position,
        Instruction,
        Tiles,
        Slow,
        RouteMatch,
        RoutePosition,
        #[serde(other)]
        Waiting,
    }
    #[derive(serde::Deserialize)]
    struct Status {
        reason: Reason,
    }
    // Only a ready frame is an image. mapsd also publishes empty frames while waiting.
    let reason = serde_json::from_slice::<Status>(&status).map_or(Reason::Waiting, |s| s.reason);
    Ok(Preview::Pending(match reason {
        Reason::Ready if image.starts_with(b"\x89PNG\r\n\x1a\n") => {
            return Ok(Preview::Ready(image));
        }
        Reason::Route | Reason::RouteMatch => "route",
        Reason::Position | Reason::RoutePosition => "position",
        Reason::Instruction => "instruction",
        Reason::Tiles => "tiles",
        Reason::Slow => "slow",
        Reason::Waiting | Reason::Ready => "waiting",
    }))
}
