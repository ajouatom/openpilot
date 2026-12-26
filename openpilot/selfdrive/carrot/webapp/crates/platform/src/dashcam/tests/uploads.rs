use super::*;

fn filenames(segment: &UploadSegment) -> Vec<&str> {
    segment
        .files
        .iter()
        .map(|file| file.name.as_str())
        .collect()
}

#[test]
fn upload_prefers_originals_and_only_adds_other_safe_files_on_request() {
    let root = Fixture::new();
    let dir = root.add(A, 0);
    for name in [
        "qcamera.mp4",
        "qcamera.ts",
        "rlog.zst",
        "rlog.bz2",
        "dcamera.hevc",
        "extra-1.dat",
        ".hidden",
        "with space",
        "blocked.Py",
        &"x".repeat(129),
    ] {
        record(&dir, name, 800);
    }
    fs::write(dir.join("empty"), []).unwrap();
    symlink("rlog.zst", dir.join("alias")).unwrap();
    fs::create_dir(dir.join("nested")).unwrap();
    let next = root.add(A, 1);
    record(&next, "qcamera.mp4", 900);
    symlink("qcamera.mp4", next.join("qcamera.ts")).unwrap();
    record(&next, "rlog", 900);
    let mut catalog = Catalog::new(root.0.clone());
    let revision = catalog.segments(A, 0, 1, false).unwrap().revision;
    let originals = catalog.upload(A, &revision, true, &[], false).unwrap();
    assert_eq!(
        filenames(&originals.segments[0]),
        ["qcamera.ts", "rlog.zst"]
    );
    assert_eq!(filenames(&originals.segments[1]), ["qcamera.mp4", "rlog"]);
    let expanded = catalog.upload(A, &revision, true, &[], true).unwrap();
    assert_ne!(expanded.stamp, originals.stamp);
    assert_eq!(
        filenames(&expanded.segments[0]),
        [
            "dcamera.hevc",
            "empty",
            "extra-1.dat",
            "qcamera.mp4",
            "qcamera.ts",
            "rlog.bz2",
            "rlog.zst",
        ]
    );
    assert_eq!(filenames(&expanded.segments[1]), ["qcamera.mp4", "rlog"]);
    for file in &expanded.segments[0].files {
        let mut reader = file.transfer().unwrap().into_verified_reader();
        let mut data = vec![0; file.size as usize];
        reader.read_exact(&mut data).unwrap();
        assert_eq!(reader.read(&mut [0; 1]).unwrap(), 0);
        assert_eq!(data, fs::read(dir.join(&file.name)).unwrap());
    }
    record(&dir, "other.dat", 920);
    assert_eq!(
        catalog
            .upload(A, &revision, true, &[], false)
            .unwrap()
            .stamp,
        originals.stamp
    );
    assert_ne!(
        catalog.upload(A, &revision, true, &[], true).unwrap().stamp,
        expanded.stamp
    );
}

#[test]
fn selected_shows_missing_logs_while_recent_skips_them_across_routes() {
    let root = Fixture::new();
    record(&root.add(OLD, 0), "rlog", 1_500);
    record(&root.add(A, 0), "rlog.bz2", 800);
    let locked = root.add(A, 1);
    record(&locked, "rlog", 850);
    symlink("missing", locked.join("writer.lock")).unwrap();
    let _writer = writing(&locked, "rlog");
    let partial = root.add(A, 2);
    record(&partial, "qcamera.ts", 900);
    symlink("qcamera.ts", partial.join("rlog")).unwrap();
    fs::write(partial.join("rlog.zst"), []).unwrap();
    record(&root.add(B, 2), "rlog", 700);
    record(&root.add(B, 10), "rlog", 600);
    record(&root.add(B, 11), "fcamera.hevc", 750);
    let mut catalog = Catalog::new(root.0.clone());
    let revision = catalog.segments(A, 0, 1, false).unwrap().revision;
    for include_all in [false, true] {
        let selected = catalog
            .upload(A, &revision, true, &["1".into()], include_all)
            .unwrap();
        assert_eq!(selected.segments.len(), 2);
        assert_eq!(filenames(&selected.segments[0]), ["rlog.bz2"]);
        assert!(selected.segments[1].files.is_empty());
        let selection = catalog
            .upload(A, &revision, false, &["1".into()], include_all)
            .unwrap();
        assert!(selection.segments[0].files.is_empty());
        let expected = [
            format!("{B}--10"),
            format!("{B}--2"),
            format!("{A}--0"),
            format!("{OLD}--0"),
        ];
        for limit in [2, 5, 10] {
            let plan = catalog.recent_upload(limit, include_all).unwrap();
            let names: Vec<_> = plan.segments.into_iter().map(|s| s.segment).collect();
            assert_eq!(names, &expected[..limit.min(expected.len())]);
        }
    }
    assert_eq!(catalog.recent_upload(1, false).unwrap_err(), Error::Invalid);
    assert_eq!(
        catalog.upload(A, "stale", true, &[], false).unwrap_err(),
        Error::Missing
    );
}

#[test]
fn verified_reader_withholds_final_byte_on_source_changes_even_for_read_exact() {
    let root = Fixture::new();
    let dir = root.add(A, 0);
    let path = dir.join("rlog");
    for change in ["grow", "truncate", "replace", "lock"] {
        record(&dir, "rlog", 810);
        let plan = Catalog::new(root.0.clone())
            .recent_upload(2, false)
            .unwrap();
        let source = &plan.segments[0].files[0];
        let mut reader = source.transfer().unwrap().into_verified_reader();
        let mut buf = [0; 4];
        reader.read_exact(&mut buf[..2]).unwrap();
        let mut writer = None;
        match change {
            "grow" => fs::write(&path, b"rlogs").unwrap(),
            "truncate" => fs::write(&path, b"rlo").unwrap(),
            "replace" => {
                fs::rename(&path, dir.join("old")).unwrap();
                record(&dir, "rlog", 810);
            }
            "lock" => {
                fs::write(dir.join("other.lock"), []).unwrap();
                writer = Some(writing(&dir, "rlog"));
            }
            _ => unreachable!(),
        }
        assert!(reader.read_exact(&mut buf[2..]).is_err(), "{change}");
        assert_eq!(buf[3], 0, "{change}");
        assert!(reader.read(&mut buf).is_err(), "{change}");
        assert!(source.transfer().is_err(), "{change}");
        drop(writer);
    }
}

#[test]
fn empty_upload_still_checks_for_growth() {
    let root = Fixture::new();
    let dir = root.add(A, 0);
    fs::write(dir.join("rlog"), b"x").unwrap();
    fs::write(dir.join("extra"), []).unwrap();
    let plan = Catalog::new(root.0.clone()).recent_upload(2, true).unwrap();
    let empty = &plan.segments[0].files[0];
    assert_eq!(empty.size, 0);
    let mut reader = empty.transfer().unwrap().into_verified_reader();
    fs::write(dir.join("extra"), b"changed").unwrap();
    assert!(reader.read(&mut [0; 1]).is_err());
}
