use super::*;
use carrot_platform::BRIGHTNESS_KEY as LIGHT;
use std::{fs, path::Path};

const VOICE: &str = "SoundLanguageSetting";
const INPUT: &str = r#"{"ShowCustomBrightness":42,"SoundLanguageSetting":"ko"}"#;

fn fixture(test: impl FnOnce(&Path, &SettingsWriter)) {
    let root = std::env::temp_dir().join(format!("cw-restore-{}", getrandom::u64().unwrap()));
    fs::create_dir_all(root.join("d")).unwrap();
    for (key, value) in [(LIGHT, "37"), (VOICE, "auto"), ("CarName", "KIA EXAMPLE")] {
        fs::write(root.join("d").join(key), value).unwrap();
    }
    let writer = SettingsWriter::open(&root, "d").unwrap();
    test(&root, &writer);
    drop(writer);
    fs::remove_dir_all(root).unwrap();
}

fn selection(files: &StateFiles, params: &Params) -> BackupRestore {
    let preview = preview(files, params, INPUT).unwrap();
    BackupRestore {
        payload: INPUT.into(),
        expected_revision: preview.revision.unwrap(),
        keys: preview.changes.into_iter().map(|row| row.key).collect(),
    }
}

#[test]
fn failed_copy_stops_before_put_and_retry_keeps_the_original_batch() {
    fixture(|root, writer| {
        let params = writer.params();
        let files = StateFiles::read_only(root).unwrap();
        let patch = selection(&files, params);
        assert_eq!(patch.keys, [LIGHT, VOICE]);
        assert!(matches!(
            apply(&files, writer, patch, None),
            Err(Unavailable)
        ));
        assert_eq!(params.setting_int(LIGHT).unwrap(), 37);
        assert_eq!(params.setting_text(VOICE).unwrap(), "auto");

        let files = StateFiles::open(root).unwrap();
        let stale = selection(&files, params);
        let result = apply_with(
            &files,
            params,
            selection(&files, params),
            None,
            |key, value| {
                assert_eq!(previous(&files).unwrap().values.len(), 2);
                if key == LIGHT {
                    writer.put_setting(key, value).unwrap();
                }
            },
        )
        .unwrap();
        assert_eq!(result.applied, [LIGHT]);
        assert_eq!(result.failed, [VOICE]);
        assert!(!result.incomplete);
        assert!(matches!(apply(&files, writer, stale, None), Err(Conflict)));
        let saved = files.read(StateFile::BeforeRestore).unwrap().unwrap();
        let light = params.setting_with_version(LIGHT).unwrap();
        drop(files);

        let files = StateFiles::open(root).unwrap();
        let retry = selection(&files, params);
        assert_eq!(retry.keys, result.failed);
        let result = apply(&files, writer, retry, None).unwrap();
        assert_eq!(result.applied, [VOICE]);
        assert!(result.failed.is_empty() && !result.incomplete);
        assert_eq!(params.setting_with_version(LIGHT).unwrap(), light);
        assert_eq!(
            files.read(StateFile::BeforeRestore).unwrap().unwrap(),
            saved
        );
        let before = previous(&files).unwrap().values;
        assert_eq!(before[LIGHT], "37");
        assert_eq!(before[VOICE], "auto");
    });
}

#[test]
fn distinguish_unconfirmed_values_from_unchanged_failures() {
    fixture(|root, writer| {
        let files = StateFiles::open(root).unwrap();
        let params = writer.params();
        let result = apply_with(
            &files,
            params,
            selection(&files, params),
            None,
            |key, value| {
                if key == LIGHT {
                    fs::remove_file(root.join("d").join(key)).unwrap();
                } else {
                    writer.put_setting(key, value).unwrap();
                }
            },
        )
        .unwrap();
        assert!(result.incomplete);
        assert_eq!(result.applied, [VOICE]);
        assert_eq!(result.failed, [LIGHT]);
        assert!(selection(&files, params).keys.is_empty());
    });
}

#[test]
fn a_damaged_history_never_turns_confirmed_values_into_retries() {
    fixture(|root, writer| {
        let files = StateFiles::open(root).unwrap();
        files.write(StateFile::History, b"broken\n").unwrap();
        let patch = selection(&files, writer.params());
        let result = apply(&files, writer, patch, Some(&audit::Observer::default())).unwrap();
        assert!(result.history_failed);
        assert_eq!(result.applied, [LIGHT, VOICE]);
        assert!(result.failed.is_empty() && !result.incomplete);
        assert!(selection(&files, writer.params()).keys.is_empty());
    });
}
