use super::*;
use std::fs::{self, File};
use std::io::Read;
use std::os::unix::fs::symlink;
use std::time::{Duration, UNIX_EPOCH};

mod downloads;
mod uploads;

const OLD: &str = "2024-07-03--12-31-01";
const A: &str = "0000000f--fffffffffe";
const B: &str = "00000010--0000000000";

struct Fixture(PathBuf);

impl Fixture {
    fn new() -> Self {
        let path =
            std::env::temp_dir().join(format!("carrot-dashcam-{:016x}", getrandom::u64().unwrap()));
        fs::create_dir(&path).unwrap();
        Self(path)
    }

    fn add(&self, route: &str, index: u32) -> PathBuf {
        let dir = self.0.join(format!("{route}--{index}"));
        fs::create_dir(&dir).unwrap();
        dir
    }
}

impl Drop for Fixture {
    fn drop(&mut self) {
        fs::remove_dir_all(&self.0).unwrap();
    }
}

#[test]
fn routes_before_the_first_recording() {
    let root = Fixture::new();
    let path = root.0.join("realdata");
    let mut catalog = Catalog::new(path.clone());
    let empty = catalog.routes(0, 10, true).unwrap();
    assert_eq!(empty.total, 0);
    assert!(!path.exists());
    fs::create_dir(&path).unwrap();
    assert_eq!(
        catalog.routes(0, 10, true).unwrap().revision,
        empty.revision
    );
    let segment = path.join(format!("{A}--0"));
    fs::create_dir(&segment).unwrap();
    record(&segment, "rlog.zst", 2000);
    assert_eq!(catalog.routes(0, 10, true).unwrap().total, 1);
    let bad = root.0.join("invalid");
    symlink(path, &bad).unwrap();
    assert_eq!(
        Catalog::new(bad).routes(0, 10, true).unwrap_err(),
        Error::Unavailable
    );
}

/// A lock is live only while its owner still writes into the folder, as loggerd does.
fn writing(dir: &Path, name: &str) -> File {
    File::options().append(true).open(dir.join(name)).unwrap()
}

fn record(dir: &Path, name: &str, end: u64) {
    let path = dir.join(name);
    fs::write(&path, name).unwrap();
    File::open(path)
        .unwrap()
        .set_modified(UNIX_EPOCH + Duration::from_secs(end))
        .unwrap();
}

#[test]
fn recovered_counter_precedes_both_older_routes_even_with_an_earlier_timestamp() {
    let root = Fixture::new();
    let duplicate = "0000000f--aaaaaaaaaa";
    for route in [A, duplicate] {
        record(&root.add(route, 2), "rlog.zst", 5000);
    }
    record(&root.add(B, 0), "rlog.zst", 1000);
    let page = Catalog::new(root.0.clone()).routes(0, 3, true).unwrap();
    let routes: Vec<_> = page.items.iter().map(|item| item.route.as_str()).collect();
    assert_eq!(routes, [B, A, duplicate]);
}

#[test]
fn numeric_order_and_page_seed_preserve_short_duration() {
    let root = Fixture::new();
    record(&root.add(OLD, 0), "rlog.bz2", 5000);
    record(&root.add(A, 1), "rlog.zst", 4000);
    record(&root.add(B, 2), "fcamera.hevc", 990);
    record(&root.add(B, 9), "qcamera.ts", 1000);
    let tail = root.add(B, 10);
    record(&tail, "rlog", 1100);
    record(&tail, "qcamera.mp4", 1030);
    record(&tail, "qcamera.ts", 1014);

    let mut catalog = Catalog::new(root.0.clone());
    let page = catalog.routes(0, 2, true).unwrap();
    assert_eq!(page.total, 3);
    let newest = &page.items[0];
    assert_eq!(newest.route, B);
    assert_eq!(newest.count, 3);
    assert_eq!((newest.start, newest.end), (930, 1014));
    assert!(newest.video);
    assert_eq!(newest.cover, format!("{B}--9"));
    assert_eq!(page.items[1].route, A);
    let next = catalog.routes(2, 2, true).unwrap();
    assert_eq!(next.revision, page.revision);
    assert_eq!(next.items[0].route, OLD);
    let names = |page: Page<Route>| page.items.into_iter().map(|r| r.route).collect::<Vec<_>>();
    let oldest = catalog.routes(0, 2, false).unwrap();
    assert_eq!(oldest.revision, page.revision);
    assert_eq!(names(oldest), [OLD, A]);
    assert_eq!(names(catalog.routes(2, 2, false).unwrap()), [B]);
    assert!(catalog.routes(9, 2, false).unwrap().items.is_empty());
    let asc = catalog.segments(B, 0, 3, false).unwrap();
    assert_eq!(
        asc.items.iter().map(|s| s.index).collect::<Vec<_>>(),
        [2, 9, 10]
    );
    assert_eq!(asc.items[1].start, 940); // Index gap.
    for (offset, descending) in [(2, false), (0, true)] {
        let segment = catalog.segments(B, offset, 1, descending).unwrap();
        assert_eq!(segment.revision, asc.revision);
        let last = &segment.items[0];
        assert_eq!((last.index, last.start, last.end), (10, 1000, 1014));
    }
    let desc = catalog.segments(B, 0, usize::MAX, true).unwrap();
    assert_eq!(
        desc.items.iter().map(|s| s.index).collect::<Vec<_>>(),
        [10, 9, 2]
    );
    assert!(
        catalog
            .segments(B, usize::MAX, 2, true)
            .unwrap()
            .items
            .is_empty()
    );
}

#[test]
fn completion_is_live_across_routes_and_deletion() {
    let root = Fixture::new();
    root.add(A, 0);
    record(&root.add(A, 1), "rlog.bz2", 800);
    let incomplete = root.add(A, 2);
    fs::write(incomplete.join("rlog"), []).unwrap();
    let newest = root.add(B, 0);
    record(&newest, "qcamera.ts", 900);
    record(&newest, "rlog.zst", 901);
    symlink("missing", newest.join("writer.lock")).unwrap();
    let writer = writing(&newest, "rlog.zst");
    let mut catalog = Catalog::new(root.0.clone());
    let page = catalog.routes(0, 10, true).unwrap();
    assert_eq!(page.total, 1);
    assert_eq!(page.items[0].count, 2);
    assert_eq!((page.items[0].start, page.items[0].end), (740, 800));
    let untimed = &catalog.segments(A, 0, 1, false).unwrap().items[0];
    assert_eq!((untimed.start, untimed.end), (0, 0));
    let name = format!("{B}--0");
    assert!(!catalog.contains(&name).unwrap());
    assert_eq!(catalog.video(&name).unwrap_err(), Error::Missing);
    assert_eq!(catalog.sources(&name).unwrap_err(), Error::Missing);
    assert_eq!(catalog.segments(B, 0, 1, true).unwrap_err(), Error::Missing);
    record(&incomplete, "rlog", 860);
    let finished = catalog.routes(0, 10, true).unwrap();
    assert_eq!(finished.items[0].count, 3);
    assert_ne!(finished.revision, page.revision);
    let trip = catalog.segments(A, 0, 1, false).unwrap();
    fs::remove_file(newest.join("writer.lock")).unwrap();
    drop(writer);
    assert_eq!(
        catalog.segments(A, 1, 1, false).unwrap().revision,
        trip.revision
    );
    assert!(catalog.contains(&name).unwrap());
    let visible = catalog.routes(0, 10, true).unwrap();
    assert_eq!(visible.total, 2);
    assert_ne!(visible.revision, finished.revision);
    // A new recording directory must not invalidate paging before it becomes visible.
    root.add(B, 1);
    assert_eq!(
        catalog.routes(0, 10, true).unwrap().revision,
        visible.revision
    );
    fs::remove_dir_all(newest).unwrap();
    assert!(!catalog.contains(&name).unwrap());
    assert_eq!(catalog.routes(0, 10, true).unwrap().total, 1);
}

#[test]
fn only_visible_unlocked_regular_files_can_be_opened() {
    let root = Fixture::new();
    let dir = root.add(A, 0);
    let name = format!("{A}--0");
    record(&dir, "qcamera.ts", 850);
    let mp4 = dir.join("qcamera.mp4");
    record(&dir, "qcamera.mp4", 870);
    record(&root.add(A, 1), "rlog", 900);
    symlink(&dir, root.0.join(format!("{A}--2"))).unwrap();
    let hidden = root.add(B, 0);
    symlink(&mp4, hidden.join("rlog")).unwrap();
    root.add("not-a-route", 1);
    let mut catalog = Catalog::new(root.0.clone());
    let routes = catalog.routes(0, 10, true).unwrap();
    assert_eq!(routes.total, 1);
    assert_eq!(routes.items[0].count, 2);
    assert_eq!(routes.items[0].cover, name);
    record(&dir, "qcamera.ts", 1100);
    let copied = catalog.routes(0, 1, true).unwrap();
    assert_eq!(copied.items[0].end, 1100);
    for invalid in [
        "../logs--0",
        "bad--1",
        "00000001--123456789a--+1",
        &format!("{name}/.."),
    ] {
        assert!(!valid_segment(invalid));
        assert_eq!(catalog.contains(invalid), Err(Error::Invalid));
        assert_eq!(catalog.video(invalid).unwrap_err(), Error::Invalid);
        assert_eq!(catalog.sources(invalid).unwrap_err(), Error::Invalid);
    }
    assert!(!catalog.contains(&format!("{A}--2")).unwrap());
    let mut video = catalog.video(&name).unwrap();
    assert!(video.mp4);
    fs::remove_file(&mp4).unwrap();
    symlink("qcamera.ts", &mp4).unwrap();
    let mut bytes = String::new();
    video.file.read_to_string(&mut bytes).unwrap();
    assert_eq!(bytes, "qcamera.mp4");
    assert!(!catalog.video(&name).unwrap().mp4);
    fs::write(dir.join("other.lock"), []).unwrap();
    let writer = writing(&dir, "qcamera.ts");
    assert_eq!(catalog.video(&name).unwrap_err(), Error::Missing);
    assert!(!catalog.segments(A, 0, 1, false).unwrap().items[0].video);
    fs::remove_file(dir.join("other.lock")).unwrap();
    drop(writer);
    fs::write(dir.join("qcamera.ts"), []).unwrap();
    assert_eq!(catalog.video(&name).unwrap_err(), Error::Missing);
}

#[test]
fn sources_choose_one_pinned_recording_per_kind() {
    use SourceKind::{Driver, Front, Qlog, Rlog, Video, Wide};
    let root = Fixture::new();
    let dir = root.add(A, 0);
    let segment = format!("{A}--0");
    for name in [
        "qcamera.ts",
        "qcamera.mp4",
        "rlog",
        "rlog.bz2",
        "rlog.zst",
        "qlog",
        "qlog.bz2",
        "fcamera.hevc",
        "fcamera.ts",
        "ecamera.ts",
        "ecamera.mp4",
        "dcamera.hevc",
    ] {
        record(&dir, name, 800);
    }
    let mut catalog = Catalog::new(root.0.clone());
    let sources = catalog.sources(&segment).unwrap();
    let expected = [
        (Video, "qcamera.mp4"),
        (Rlog, "rlog.zst"),
        (Qlog, "qlog.bz2"),
        (Front, "fcamera.hevc"),
        (Wide, "ecamera.ts"),
        (Driver, "dcamera.hevc"),
    ];
    assert_eq!(sources.len(), expected.len());
    for ((kind, mut source), (expected_kind, name)) in sources.into_iter().zip(expected) {
        assert_eq!((kind, source.name), (expected_kind, name));
        assert_eq!(source.size, name.len() as u64);
        assert_eq!(catalog.source(&segment, kind).unwrap().name, name);
        fs::remove_file(dir.join(name)).unwrap();
        let mut bytes = String::new();
        source.file.read_to_string(&mut bytes).unwrap();
        assert_eq!(bytes, name);
    }
    assert_eq!(catalog.source(&segment, Qlog).unwrap().name, "qlog");
}

#[test]
fn partial_exports_skip_unsafe_files_and_reject_a_live_writer() {
    use SourceKind::{Driver, Qlog};
    let root = Fixture::new();
    let dir = root.add(A, 0);
    let segment = format!("{A}--0");
    record(&root.add(A, 1), "rlog", 900);
    record(&dir, "dcamera.mp4", 800);
    symlink("dcamera.mp4", dir.join("dcamera.hevc")).unwrap();
    fs::create_dir(dir.join("qlog.zst")).unwrap();
    fs::write(dir.join("qlog.bz2"), []).unwrap();
    let mut catalog = Catalog::new(root.0.clone());
    assert!(catalog.sources(&segment).unwrap().is_empty());
    assert_eq!(
        catalog.source(&segment, Driver).unwrap_err(),
        Error::Missing
    );
    record(&dir, "qlog", 800);
    let sources = catalog.sources(&segment).unwrap();
    assert_eq!(sources.len(), 1);
    assert_eq!((sources[0].0, sources[0].1.name), (Qlog, "qlog"));
    symlink("missing", dir.join("writer.lock")).unwrap();
    let _writer = writing(&dir, "qlog");
    assert_eq!(catalog.source(&segment, Qlog).unwrap_err(), Error::Missing);
    assert_eq!(catalog.sources(&segment).unwrap_err(), Error::Missing);
}

/// Power was cut while recording: loggerd never came back to remove its locks.
fn power_cut(root: &Fixture, route: &str, index: u32) -> PathBuf {
    let dir = root.add(route, index);
    for name in ["rlog.zst", "qcamera.ts", "fcamera.hevc", "ecamera.hevc"] {
        record(&dir, name, 900);
    }
    fs::write(dir.join("qlog.zst"), []).unwrap();
    for name in [
        "rlog.lock",
        "qcamera.ts.lock",
        "fcamera.hevc.lock",
        "ecamera.hevc.lock",
    ] {
        fs::write(dir.join(name), []).unwrap();
    }
    dir
}

#[test]
fn locks_left_by_a_power_cut_do_not_hide_the_last_recording() {
    let root = Fixture::new();
    record(&root.add(A, 0), "rlog.zst", 840);
    power_cut(&root, A, 1);
    let segment = format!("{A}--1");
    let mut catalog = Catalog::new(root.0.clone());
    let page = catalog.routes(0, 10, true).unwrap();
    assert_eq!((page.items[0].count, page.items[0].video), (2, true));
    let listed = catalog.segments(A, 0, 10, true).unwrap();
    assert!(listed.items[0].video);
    assert!(!catalog.video(&segment).unwrap().mp4);
    assert_eq!(catalog.sources(&segment).unwrap().len(), 4);

    let download = catalog.download(A, &listed.revision, false, &["1".into()]);
    let files = download.unwrap().files;
    assert_eq!(files.len(), 4);
    for file in files {
        let mut bytes = Vec::new();
        let transfer = file.transfer().unwrap();
        transfer.copy_to(&mut bytes, |_| true).unwrap();
        assert_eq!(bytes, file.name.as_bytes());
    }
    let recent = catalog.recent_upload(2, false).unwrap();
    assert_eq!(recent.segments[0].segment, segment);
    // The markers themselves are not recordings.
    let all = catalog.recent_upload(2, true).unwrap();
    let names: Vec<_> = all.segments[0].files.iter().map(|f| &f.name).collect();
    assert_eq!(
        names,
        [
            "ecamera.hevc",
            "fcamera.hevc",
            "qcamera.ts",
            "qlog.zst",
            "rlog.zst"
        ]
    );
    assert!(all.segments[0].files[0].transfer().is_ok());
}

#[test]
fn a_segment_change_never_shows_the_new_recording_early() {
    let root = Fixture::new();
    record(&root.add(A, 0), "rlog.zst", 840);
    let mut catalog = Catalog::new(root.0.clone());
    let mut count = || catalog.routes(0, 10, true).unwrap().items[0].count;
    assert_eq!(count(), 1);
    // loggerd creates the folder, its lock and only then the first file.
    let next = root.add(A, 1);
    assert_eq!(count(), 1);
    fs::write(next.join("rlog.lock"), []).unwrap();
    assert_eq!(count(), 1);
    let rlog = File::create(next.join("rlog.zst")).unwrap();
    assert_eq!(count(), 1);
    fs::write(next.join("rlog.zst"), b"data").unwrap();
    assert_eq!(count(), 1);
    // The lock goes first when a segment ends.
    fs::remove_file(next.join("rlog.lock")).unwrap();
    drop(rlog);
    assert_eq!(count(), 2);
}

#[test]
fn late_clock_correction_updates_route_and_segment_without_renaming_files() {
    use rustix::fs::{XattrFlags, fsetxattr};
    let root = Fixture::new();
    let segment = root.add(A, 0);
    record(&segment, "qcamera.ts", 5000);
    record(&segment, "rlog.zst", 5000);
    let dir = File::open(&segment).unwrap();
    let mut catalog = Catalog::new(root.0.clone());
    let set =
        |value: &[u8]| fsetxattr(&dir, "user.carrot.clock", value, XattrFlags::empty()).unwrap();
    for raw in [
        b"bad".as_slice(),
        b"1760000060 1760000000",
        b"9999999900 9999999960",
    ] {
        set(raw);
        assert_eq!(catalog.routes(0, 1, true).unwrap().items[0].end, 5000);
    }
    set(b"1760000000 1760000014");
    let route = &catalog.routes(0, 1, true).unwrap().items[0];
    assert_eq!((route.start, route.end), (1760000000, 1760000014));
    let item = &catalog.segments(A, 0, 1, true).unwrap().items[0];
    assert_eq!((item.start, item.end), (route.start, route.end));
}
