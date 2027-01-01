//! carrot 8a0dc87d1 `boot_cleanup.py`: when the power goes during a drive, loggerd's locks
//! stay, and the deleter never frees a locked segment.
use std::{
    fs,
    io::{self, ErrorKind},
    path::Path,
};

const LOCKS: [&str; 5] = [
    "rlog.lock",
    "fcamera.hevc.lock",
    "ecamera.hevc.lock",
    "dcamera.hevc.lock",
    "qcamera.ts.lock",
];

/// `<8 hex>--<10 hex>--<number>`, or `<date>--<time>--<number>` of older recordings.
fn segment(name: &str) -> bool {
    let digits = |text: &str| !text.is_empty() && text.bytes().all(|b| b.is_ascii_digit());
    let hex = |text: &str, size| {
        text.len() == size && text.bytes().all(|b| matches!(b, b'0'..=b'9' | b'a'..=b'f'))
    };
    let clock = |text: &str, sizes: [usize; 3]| {
        text.split('-').map(str::len).eq(sizes) && text.split('-').all(digits)
    };
    let parts: Vec<_> = name.split("--").collect();
    let [left, right, number] = parts[..] else {
        return false;
    };
    digits(number)
        && (hex(left, 8) && hex(right, 10) || clock(left, [4, 2, 2]) && clock(right, [2, 2, 2]))
}

/// Once per boot: `/dev/shm` outlives a manager restart, during which loggerd may be writing.
pub(crate) fn clear(recordings: &Path, shm: &Path) -> io::Result<()> {
    match fs::File::create_new(shm.join(".carrot_recording_locks_checked")) {
        Err(error) if error.kind() == ErrorKind::AlreadyExists => return Ok(()),
        marker => marker?,
    };
    let entries = match fs::read_dir(recordings) {
        Err(error) if error.kind() == ErrorKind::NotFound => return Ok(()),
        entries => entries?,
    };
    for entry in entries {
        let entry = entry?;
        // The type is of the entry itself: a link is not followed.
        if !entry.file_name().to_str().is_some_and(segment) || !entry.file_type()?.is_dir() {
            continue;
        }
        for lock in LOCKS {
            match fs::remove_file(entry.path().join(lock)) {
                Err(error) if error.kind() != ErrorKind::NotFound => {
                    eprintln!("Could not clear {lock} of {:?}: {error}", entry.path());
                }
                _ => {}
            }
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_first_start_of_a_boot_frees_the_segments_and_nothing_else() {
        for name in ["00000083--cafc573199--191", "2026-12-31--12-00-59--0"] {
            assert!(segment(name), "{name}");
        }
        for name in [
            "boot",
            "00000083--cafc573199",
            "00000083--cafc573199--",
            "00000083--cafc57319g--1",
        ] {
            assert!(!segment(name), "{name}");
        }
        let root = tempfile::tempdir().unwrap();
        let [recordings, shm] = ["realdata", "shm"].map(|name| root.path().join(name));
        let drive = recordings.join("00000083--cafc573199--191");
        let other = recordings.join("boot");
        for directory in [&drive, &other, &shm] {
            fs::create_dir_all(directory).unwrap();
        }
        let [lock, kept, log, foreign] = [
            drive.join("rlog.lock"),
            drive.join("upload.lock"),
            drive.join("rlog"),
            other.join("rlog.lock"),
        ];
        for file in [&lock, &kept, &log, &foreign] {
            fs::write(file, b"").unwrap();
        }
        std::os::unix::fs::symlink(&other, recordings.join("00000083--cafc573199--192")).unwrap();
        clear(&recordings, &shm).unwrap();
        assert!(!lock.exists());
        assert!(kept.exists() && log.exists() && foreign.exists());
        // The manager starts again while loggerd writes.
        fs::write(&lock, b"").unwrap();
        clear(&recordings, &shm).unwrap();
        assert!(lock.exists());
    }

    #[test]
    fn a_device_without_recordings_starts() {
        let shm = tempfile::tempdir().unwrap();
        clear(&shm.path().join("missing"), shm.path()).unwrap();
    }
}
