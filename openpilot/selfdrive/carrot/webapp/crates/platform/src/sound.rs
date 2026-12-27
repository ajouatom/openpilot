//! The playback manifest and the file reader share one allowlist.
use crate::{Directory, ReadError};
use std::path::Path;

const MAX_WAV: u64 = 1024 * 1024;
const PACKS: [&str; 3] = ["sounds", "sounds_chs", "sounds_eng"];

// AudibleAlert ids 6 and 7 share a file but have different playback modes.
pub fn alerts(tizi: bool) -> impl Iterator<Item = (u8, &'static str)> {
    [
        (
            1,
            if tizi {
                "engage_tizi.wav"
            } else {
                "engage.wav"
            },
        ),
        (
            2,
            if tizi {
                "disengage_tizi.wav"
            } else {
                "disengage.wav"
            },
        ),
        (3, "refuse.wav"),
        (4, "warning_soft.wav"),
        (5, "warning_immediate.wav"),
        (6, "prompt.wav"),
        (7, "prompt.wav"),
        (8, "prompt_distracted.wav"),
        (9, "audio_turn.wav"),
        (10, "tici_engaged.wav"),
        (11, "tici_disengaged.wav"),
        (12, "traffic_sign_green.wav"),
        (13, "traffic_sign_changed.wav"),
        (14, "audio_lane_change.wav"),
        (15, "audio_stopping.wav"),
        (16, "audio_auto_hold.wav"),
        (17, "audio_engage.wav"),
        (18, "audio_disengage.wav"),
        (19, "audio_traffic_error.wav"),
        (20, "audio_car_watchout.wav"),
        (21, "audio_speed_down.wav"),
        (22, "audio_stopstop.wav"),
        (23, "reverse_gear.wav"),
        (24, "audio_1.wav"),
        (25, "audio_2.wav"),
        (26, "audio_3.wav"),
        (27, "audio_4.wav"),
        (28, "audio_5.wav"),
        (29, "audio_6.wav"),
        (30, "audio_7.wav"),
        (31, "audio_8.wav"),
        (32, "audio_9.wav"),
        (33, "audio_10.wav"),
        // soundd plays a prompt for radarCutin and systemReady. The other
        // reserved ids (nnff and radarStationaryLead) have no playback entry.
        (35, "prompt.wav"),
        (37, "prompt.wav"),
    ]
    .into_iter()
}

pub fn pack(language: &str) -> &'static str {
    let normalized = language.trim().replace('_', "-").to_ascii_lowercase();
    let code = normalized.strip_prefix("main-").unwrap_or(&normalized);
    if code == "ko" || code.starts_with("ko-") {
        PACKS[0]
    } else if code.starts_with("zh") {
        PACKS[1]
    } else {
        PACKS[2]
    }
}

pub fn read(root: &Path, tizi: bool, asset: &str) -> Result<Vec<u8>, ReadError> {
    let (pack, file) = asset.split_once('.').ok_or(ReadError::InvalidPath)?;
    if !PACKS.contains(&pack) || !alerts(tizi).any(|(_, name)| name == file) {
        return Err(ReadError::InvalidPath);
    }
    let directory = Directory::open(root)?.child(Path::new(pack))?;
    let bytes = directory.read(file, MAX_WAV)?;
    if !bytes.starts_with(b"RIFF") || bytes.get(8..12) != Some(b"WAVE") {
        return Err(ReadError::Malformed);
    }
    Ok(bytes)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::{fs, os::unix::fs::symlink};

    #[test]
    fn every_manifest_entry_has_a_bounded_wav_in_each_pack() {
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../../../assets");
        for tizi in [false, true] {
            assert!(alerts(tizi).map(|(id, _)| id).eq((1..=33).chain([35, 37])));
            for pack in PACKS {
                for (_, name) in alerts(tizi) {
                    let asset = format!("{pack}.{name}");
                    read(&root, tizi, &asset).unwrap_or_else(|err| panic!("{asset}: {err:?}"));
                }
            }
        }
    }

    #[test]
    fn only_regular_manifest_wavs_are_readable() {
        let root =
            std::env::temp_dir().join(format!("carrot-sound-{:016x}", getrandom::u64().unwrap()));
        fs::create_dir(&root).unwrap();
        let pack = root.join("sounds");
        fs::create_dir(&pack).unwrap();
        let file = pack.join("prompt.wav");
        fs::write(&file, b"bad").unwrap();
        symlink(&file, pack.join("engage.wav")).unwrap();
        symlink(&pack, root.join("sounds_eng")).unwrap();
        for asset in [
            "sounds.../prompt.wav",
            "sounds.prompt.wav/..",
            "sounds.nnff.wav",
            "sounds.engage_tizi.wav",
            "sounds.engage.wav",
            "sounds_eng.prompt.wav",
            "other.prompt.wav",
        ] {
            assert_eq!(read(&root, false, asset), Err(ReadError::InvalidPath));
        }
        assert_eq!(
            read(&root, false, "sounds.prompt.wav"),
            Err(ReadError::Malformed)
        );
        fs::File::create(file)
            .unwrap()
            .set_len(MAX_WAV + 1)
            .unwrap();
        assert_eq!(
            read(&root, false, "sounds.prompt.wav"),
            Err(ReadError::TooLarge)
        );
        fs::remove_dir_all(root).unwrap();
    }
}
