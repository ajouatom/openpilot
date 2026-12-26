use super::*;
use std::fs;
use std::os::unix::fs::symlink;
use std::time::{Duration, UNIX_EPOCH};

struct Fixture(PathBuf);

impl Fixture {
    fn new() -> Self {
        let root = std::env::temp_dir().join(format!(
            "carrot-recordings-{:016x}",
            getrandom::u64().unwrap()
        ));
        fs::create_dir(&root).unwrap();
        Self(root)
    }

    fn catalog(&self) -> Recordings {
        Recordings::new(vec![self.0.clone()])
    }
}

impl Drop for Fixture {
    fn drop(&mut self) {
        fs::remove_dir_all(&self.0).unwrap();
    }
}

fn save(path: &Path, bytes: &[u8], modified: u64) {
    fs::write(path, bytes).unwrap();
    File::open(path)
        .unwrap()
        .set_modified(UNIX_EPOCH + Duration::from_secs(modified))
        .unwrap();
}

#[test]
fn pages_distinguish_duplicate_names_and_ignore_unsafe_entries() {
    let root = Fixture::new();
    let other = root.0.join("Movies");
    fs::create_dir(&other).unwrap();
    save(&root.0.join("clip.TS"), b"first", 100);
    save(&other.join("clip.TS"), b"second", 200);
    save(&other.join("a.HEVC"), b"third", 200);
    fs::write(root.0.join("empty.mp4"), []).unwrap();
    fs::write(root.0.join("clip.txt"), b"invalid").unwrap();
    fs::write(root.0.join("secret"), b"private").unwrap();
    fs::hard_link(root.0.join("secret"), root.0.join("alias.ts")).unwrap();
    symlink(other.join("clip.TS"), root.0.join("link.ts")).unwrap();
    fs::create_dir(root.0.join("dir.ts")).unwrap();
    let alias = root.0.join("alias");
    symlink(&root.0, &alias).unwrap();
    let missing = root.0.join("missing");
    let mut catalog = Recordings::new(vec![
        root.0.clone(),
        root.0.join("."),
        other,
        alias.join("Movies"),
        missing.clone(),
    ]);
    let first = catalog.list(0, 2, true).unwrap();
    let last = catalog.list(2, usize::MAX, true).unwrap();
    assert_eq!(first.total, 3);
    assert_eq!(first.revision, last.revision);
    assert_eq!(first.items[0].name, "clip.TS");
    assert_eq!(first.items[0].ext, "ts");
    assert_eq!(first.items[0].size, 6);
    assert_eq!(first.items[1].ext, "hevc");
    assert_eq!(last.items[0].modified, 100);
    assert_ne!(first.items[0].id, last.items[0].id);
    let oldest = catalog.list(0, 1, false).unwrap();
    assert_eq!(oldest.revision, first.revision);
    assert_eq!(oldest.items[0].id, last.items[0].id);
    assert!(catalog.list(usize::MAX, 10, true).unwrap().items.is_empty());
    assert!(!missing.exists());
    assert_eq!(catalog.open("../clip.TS").unwrap_err(), Error::Invalid);
}

#[test]
fn replacements_and_symlinks_invalidate_cached_handles_and_deletes() {
    let root = Fixture::new();
    let path = root.0.join("clip.mkv");
    save(&path, b"old", 100);
    let mut catalog = root.catalog();
    let page = catalog.list(0, 1, true).unwrap();
    let id = &page.items[0].id;
    let (_, mut pinned) = root.catalog().open(id).unwrap();
    let replacement = root.0.join("new");
    save(&replacement, b"new", 100);
    fs::rename(&replacement, &path).unwrap();
    assert_eq!(catalog.open(id).unwrap_err(), Error::Missing);
    assert_eq!(catalog.remove(id), Err(Error::Missing));
    assert_eq!(fs::read(&path).unwrap(), b"new");
    assert_eq!(std::io::read_to_string(&mut pinned).unwrap(), "old");
    let updated = catalog.list(0, 1, true).unwrap();
    assert_ne!(updated.revision, page.revision);
    fs::rename(&path, &replacement).unwrap();
    symlink(&replacement, &path).unwrap();
    assert_eq!(catalog.remove(&updated.items[0].id), Err(Error::Missing));
    assert!(path.is_symlink());
    assert_eq!(fs::read(&replacement).unwrap(), b"new");
}

#[cfg(target_os = "linux")]
#[test]
fn an_unfinished_movie_is_protected_only_while_it_is_written() {
    let root = Fixture::new();
    let path = root.0.join("20261220-141500.MP4");
    save(&path, b"\0\0\0\0mdatpayload", 100);
    let recorder = File::options().append(true).open(&path).unwrap();
    let mut catalog = root.catalog();
    let entry = catalog.list(0, 1, true).unwrap().items.pop().unwrap();
    assert!(entry.active);
    assert!(catalog.open(&entry.id).unwrap().0.active);
    assert_eq!(catalog.remove(&entry.id), Err(Error::Conflict));
    assert!(path.is_file());
    // Power cut: the recorder is gone and the index was never written.
    drop(recorder);
    let entry = catalog.list(0, 1, true).unwrap().items.pop().unwrap();
    assert!(!entry.active);
    assert_eq!(entry.duration_ms, None);
    assert!(!catalog.open(&entry.id).unwrap().0.active);
    catalog.remove(&entry.id).unwrap();
    assert!(!path.exists());
}

#[cfg(target_os = "linux")]
#[test]
fn recheck_writers_at_delete_and_allow_readers() {
    let root = Fixture::new();
    let path = root.0.join("clip.mp4");
    save(&path, b"\0\0\0\x10moov\0\0\0\x08free", 100);
    let mut catalog = root.catalog();
    let page = catalog.list(0, 1, true).unwrap();
    let entry = &page.items[0];
    assert!(!entry.active);
    let (_, reader) = catalog.open(&entry.id).unwrap();
    let writer = File::options().append(true).open(&path).unwrap();
    assert_eq!(catalog.remove(&entry.id), Err(Error::Conflict));
    assert!(catalog.list(0, 1, true).unwrap().items[0].active);
    drop(writer);
    catalog.remove(&entry.id).unwrap();
    assert_eq!(reader.metadata().unwrap().len(), entry.size);
    assert_eq!(catalog.list(0, 1, true).unwrap().total, 0);
    assert_eq!(fs::read_dir(&root.0).unwrap().count(), 0);
}

#[cfg(target_os = "linux")]
#[test]
fn a_recorder_whose_files_are_hidden_is_not_taken_for_none() {
    // The first process belongs to root on the test machine and on the device.
    if fs::read_dir("/proc/1/fd").is_ok() {
        return;
    }
    let name = fs::read_to_string("/proc/1/comm").unwrap();
    assert_eq!(writers(Some(name.trim())), Err(Error::Unavailable));
    assert!(writers(Some("no-such-process")).is_ok());
    assert!(writers(None).is_ok());
}

#[cfg(target_os = "linux")]
#[test]
fn an_ended_recorder_that_nobody_collected_blocks_nothing() {
    let mut child = std::process::Command::new("true").spawn().unwrap();
    let args = format!("/proc/{}/cmdline", child.id());
    while !fs::read(&args).unwrap().is_empty() {
        std::thread::sleep(Duration::from_millis(5));
    }
    let hidden = fs::read_dir(format!("/proc/{}/fd", child.id())).is_err();
    let result = writers(Some("true"));
    child.wait().unwrap();
    assert!(result.is_ok(), "hidden: {hidden}");
}

#[cfg(target_os = "linux")]
#[test]
fn growing_recording_keeps_older_pages_reachable_without_reusing_file_ids() {
    use std::io::Write;
    let root = Fixture::new();
    let path = root.0.join("current.mp4");
    save(&root.0.join("earlier.ts"), b"previous", 20);
    save(&path, b"header", 100);
    let mut writer = File::options().append(true).open(path).unwrap();
    let mut catalog = root.catalog();
    let page = catalog.list(0, 1, true).unwrap();
    writer.write_all(b"frames").unwrap();
    let next = catalog.list(1, 1, true).unwrap();
    assert_eq!(next.revision, page.revision);
    assert_eq!(next.items[0].name, "earlier.ts");
    assert_ne!(
        catalog.list(0, 1, true).unwrap().items[0].id,
        page.items[0].id
    );
    assert_eq!(catalog.remove(&page.items[0].id), Err(Error::Missing));
}

#[cfg(target_os = "linux")]
#[test]
fn raced_new_version_is_restored_after_claim() {
    let root = Fixture::new();
    let folder = Folder::open(&root.0).unwrap();
    let path = root.0.join("clip.ts");
    save(&path, b"old", 100);
    let expected = folder.stat("clip.ts").unwrap();
    let new = root.0.join("new");
    save(&new, b"new", 100);
    fs::rename(&new, &path).unwrap();
    assert_eq!(discard(&folder, "clip.ts", &expected), Err(Error::Conflict));
    assert_eq!(fs::read(path).unwrap(), b"new");
    assert_eq!(fs::read_dir(&root.0).unwrap().count(), 1);
}
