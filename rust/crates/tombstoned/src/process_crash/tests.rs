use super::store::*;
use openpilot_logging::{Fields, Value};
use std::{fs, io};
fn event(index: usize) -> Fields {
    fields(
        format!(
            r#"{{"id":"1-2-{index}","name":"worker","pid":2,"exitcode":-6,"git_commit":"owned"}}"#
        )
        .as_bytes(),
    )
    .unwrap()
}
fn record(store: &Store, index: usize, text: &str) {
    store
        .record(
            Prepared::capture(
                event(index),
                1700000000.0,
                |_| Ok(text.into()),
                |_| Err(io::Error::other("missing Params")),
            )
            .unwrap(),
        )
        .unwrap();
}
#[test]
fn retained_snapshot_survives_restart() {
    let directory = tempfile::tempdir().unwrap();
    let store = Store::new(directory.path().into());
    record(&store, 1, "original traceback");
    let path = directory.path().join("1-2-1.json");
    let text = fs::read(path.with_extension("txt")).unwrap();
    let restarted = Store::new(directory.path().into());
    record(&restarted, 1, "new contents must not replace evidence");
    let report = fields(&fs::read(&path).unwrap()).unwrap();
    assert_eq!(report["sent"], Value::Array(Vec::new()));
    assert_eq!(fs::read(path.with_extension("txt")).unwrap(), text);
}
#[test]
fn retention_caps_twenty_reports() {
    let directory = tempfile::tempdir().unwrap();
    let store = Store::new(directory.path().into());
    for index in 0..23 {
        record(&store, index, "traceback");
        std::thread::sleep(std::time::Duration::from_millis(1));
    }
    assert_eq!(fs::read_dir(directory.path()).unwrap().count(), 40);
    for index in 0..3 {
        assert!(!directory.path().join(format!("1-2-{index}.json")).exists());
    }
}
