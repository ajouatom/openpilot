use super::*;
use crate::transfer::TransferError;

#[test]
fn exact_selection_preserves_numeric_aliases_gaps_and_source_preferences() {
    let root = Fixture::new();
    let alias = root.0.join(format!("{A}--02"));
    fs::create_dir(&alias).unwrap();
    record(&alias, "qcamera.ts", 810);
    record(&root.add(A, 2), "qlog", 810);
    record(&root.add(A, 7), "rlog", 900);
    let last = root.add(A, 10);
    for file in [
        "rlog.zst",
        "rlog",
        "qlog.bz2",
        "qcamera.mp4",
        "qcamera.ts",
        "fcamera.hevc",
        "ecamera.mp4",
        "dcamera.hevc",
        "unrelated",
    ] {
        record(&last, file, 950);
    }
    let mut catalog = Catalog::new(root.0.clone());
    let page = catalog.segments(A, 1, 1, true).unwrap();
    let plan = catalog
        .download(A, &page.revision, false, &["10".into(), "02".into()])
        .unwrap();
    assert_eq!(plan.segments, [format!("{A}--02"), format!("{A}--10")]);
    assert_eq!(plan.indices, [2, 10]);
    let excluded = Catalog::new(root.0.clone())
        .download(A, &page.revision, true, &["2".into(), "7".into()])
        .unwrap();
    assert_eq!(excluded.stamp, plan.stamp);
    let all = catalog.download(A, &page.revision, true, &[]).unwrap();
    assert_eq!(all.indices, [2, 2, 7, 10]);
    assert_ne!(plan.stamp, all.stamp);
    assert!(!format!("{plan:?}").contains(root.0.to_str().unwrap()));
    assert_eq!(plan.files.len(), 7);
    for segment in &plan.segments {
        let sources = catalog.sources(segment).unwrap();
        let files: Vec<_> = plan
            .files
            .iter()
            .filter(|file| &file.segment == segment)
            .collect();
        assert_eq!(sources.len(), files.len());
        for ((kind, source), file) in sources.into_iter().zip(files) {
            assert_eq!(
                (file.kind, file.name, file.size),
                (kind, source.name, source.size)
            );
            let mut bytes = Vec::new();
            file.transfer()
                .unwrap()
                .copy_to(&mut bytes, |_| true)
                .unwrap();
            assert_eq!(bytes, source.name.as_bytes());
        }
    }
}

#[test]
fn only_exact_ids_from_the_current_visible_route_are_admitted() {
    let root = Fixture::new();
    record(&root.add(OLD, 3), "rlog", 800);
    record(&root.add(A, 0), "rlog", 850);
    record(&root.add(A, 2), "rlog", 900);
    let hidden = root.add(A, 4);
    record(&hidden, "qcamera.ts", 950);
    let mut catalog = Catalog::new(root.0.clone());
    let revision = catalog.segments(A, 0, 1, false).unwrap().revision;
    for all in [true, false] {
        for id in ["3", "4", "00", "+2", "", "../0", &format!("{A}--2")] {
            assert_eq!(
                catalog
                    .download(A, &revision, all, &[id.into()])
                    .unwrap_err(),
                Error::Invalid
            );
        }
        for ids in [["0".into(), "0".into()], ["0".into(), "4".into()]] {
            assert_eq!(
                catalog.download(A, &revision, all, &ids).unwrap_err(),
                Error::Invalid
            );
        }
    }
    assert_eq!(
        catalog.download(A, &revision, false, &[]).unwrap_err(),
        Error::Invalid
    );
    assert_eq!(
        catalog
            .download(A, &revision, true, &["0".into(), "2".into()])
            .unwrap_err(),
        Error::Invalid
    );
    assert_eq!(
        catalog.download("../", &revision, true, &[]).unwrap_err(),
        Error::Invalid
    );
    record(&hidden, "rlog", 950);
    assert_eq!(
        catalog.download(A, &revision, true, &[]).unwrap_err(),
        Error::Missing
    );
}

#[test]
fn absent_and_locked_files_remain_missing_in_the_preview() {
    let root = Fixture::new();
    let dir = root.add(A, 0);
    record(&root.add(A, 1), "rlog", 900);
    symlink("../private", dir.join("qlog")).unwrap();
    fs::write(root.0.join("private"), b"outside").unwrap();
    fs::write(dir.join("qcamera.ts"), []).unwrap();
    let mut catalog = Catalog::new(root.0.clone());
    let revision = catalog.segments(A, 0, 1, false).unwrap().revision;
    let mut preview = || {
        catalog
            .download(A, &revision, false, &["0".into()])
            .unwrap()
    };
    let empty = preview();
    assert_eq!(empty.indices, [0]);
    assert!(empty.files.is_empty());
    record(&dir, "dcamera.hevc", 850);
    let ready = preview();
    assert_eq!(ready.files.len(), 1);
    assert_ne!(empty.stamp, ready.stamp);
    let transfer = ready.files[0].transfer().unwrap();
    symlink("missing", dir.join("writer.lock")).unwrap();
    let _writer = writing(&dir, "dcamera.hevc");
    assert!(preview().files.is_empty());
    assert!(matches!(ready.files[0].transfer(), Err(Error::Missing)));
    assert_eq!(
        transfer.copy_to(&mut Vec::new(), |_| true),
        Err(TransferError::Changed)
    );
}

#[test]
fn same_length_replacement_invalidates_the_stamp_and_any_open_transfer() {
    let root = Fixture::new();
    let dir = root.add(A, 0);
    record(&dir, "rlog", 800);
    let mut catalog = Catalog::new(root.0.clone());
    let revision = catalog.segments(A, 0, 1, false).unwrap().revision;
    let mut preview = || catalog.download(A, &revision, true, &[]).unwrap();
    let original = preview();
    let transfer = original.files[0].transfer().unwrap();
    let result = transfer.copy_to(&mut Vec::new(), |progress| {
        if progress.copied > 0 && !dir.join("old").exists() {
            fs::rename(dir.join("rlog"), dir.join("old")).unwrap();
            record(&dir, "rlog", 800);
        }
        true
    });
    assert_eq!(result, Err(TransferError::Changed));
    assert!(original.files[0].transfer().is_err());
    let replacement = preview();
    assert_ne!(original.stamp, replacement.stamp);
    fs::rename(dir.join("rlog"), dir.join("current")).unwrap();
    symlink("current", dir.join("rlog")).unwrap();
    assert!(replacement.files[0].transfer().is_err());
}

#[test]
fn replacing_the_segment_with_a_link_to_the_same_files_aborts_copy() {
    let root = Fixture::new();
    let dir = root.add(A, 0);
    record(&dir, "rlog", 800);
    let mut catalog = Catalog::new(root.0.clone());
    let revision = catalog.segments(A, 0, 1, false).unwrap().revision;
    let plan = catalog.download(A, &revision, true, &[]).unwrap();
    let transfer = plan.files[0].transfer().unwrap();
    let moved = root.0.join("moved");
    fs::rename(&dir, &moved).unwrap();
    symlink(&moved, &dir).unwrap();
    assert!(plan.files[0].transfer().is_err());
    assert_eq!(
        transfer.copy_to(&mut Vec::new(), |_| true),
        Err(TransferError::Changed)
    );
}
