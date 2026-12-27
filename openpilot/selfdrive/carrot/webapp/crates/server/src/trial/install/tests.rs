use super::{contract, retained, run, verify::tests as fixture};
use crate::trial::{
    Entry,
    state::{NEXT, Slot, Store},
    verify::{self, digest},
};
use std::{
    env::consts::ARCH,
    fs,
    os::unix::fs::PermissionsExt,
    path::{Path, PathBuf},
};

const CARROT: &str = "openpilot/selfdrive/carrot";
const CATALOG: &str = "openpilot/selfdrive/carrot_settings.json";

struct Host {
    data: PathBuf,
    repo: PathBuf,
    root: PathBuf,
    store: Store,
}

impl Drop for Host {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.data);
    }
}

impl Host {
    /// A device that has never had this web.
    fn new() -> Self {
        let id = getrandom::u64().unwrap();
        let data = std::env::temp_dir().join(format!("carrot-install-{id:016x}"));
        let (repo, root) = (data.join("openpilot"), data.join("carrot"));
        fixture::put(&repo.join(CATALOG), fixture::CATALOG, 0o600);
        fs::create_dir(&root).unwrap();
        let store = Store::open(
            Entry::Rehearsal(Some([192, 0, 2, 10].into())),
            root.clone(),
            data.join("watch"),
        )
        .unwrap();
        Self {
            data,
            repo,
            root,
            store,
        }
    }

    fn delivery(&self) -> PathBuf {
        self.repo.join(CARROT).join("web_prebuilt").join(ARCH)
    }

    /// Built from another source tree than this checkout.
    fn deliver(&self, commit: char) -> String {
        let build = fixture::build(commit);
        let delivery = self.delivery();
        let _ = fs::remove_dir_all(&delivery);
        let manifest = fixture::package(&delivery.join("package"), &build);
        let manifest = serde_json::to_vec(&manifest).unwrap();
        let approval = serde_json::to_vec(&serde_json::json!({
            "format": 2, "arch": ARCH, "source": &build[..40],
            "manifest_sha256": digest(&manifest), "tree_sha256": digest(b"source tree"),
            "archive_sha256": digest(b""),
        }))
        .unwrap();
        fixture::put(&delivery.join("package/manifest.json"), &manifest, 0o600);
        fixture::put(&delivery.join("release.json"), approval, 0o600);
        build
    }

    fn queued(&self) -> String {
        fs::read_to_string(self.root.join(NEXT)).unwrap_or_default()
    }
}

#[test]
fn a_complete_package_starts_on_any_checkout() {
    let host = Host::new();
    let build = host.deliver('a');
    // Other commits, an unfinished edit, wrong modes and no usable Git at all.
    fs::write(host.repo.join(CATALOG), "{\"other\":1}").unwrap();
    let page = host.delivery().join("package/static/index.html");
    fs::set_permissions(page, fs::Permissions::from_mode(0o777)).unwrap();
    run(&host.store, None).unwrap();
    assert!(host.queued().contains(&build));
    // More commits can arrive between the installation and the next launch.
    fs::remove_file(host.repo.join(CATALOG)).unwrap();
    let package = retained(&host.store, &build, Slot::Proposed).unwrap();
    // The copy for a later launch without a checkout is the packaged one.
    assert_eq!(fs::read(package.catalog).unwrap(), fixture::CATALOG);
}

#[test]
fn a_changed_package_is_refused_before_it_is_queued() {
    let host = Host::new();
    let page = "package/static/intro.html";
    type Change = fn(&Path);
    let changes: [(&str, Change); 6] = [
        (page, |path| fs::write(path, "changed").unwrap()),
        (page, |path| fs::write(path, "").unwrap()),
        (page, |path| fs::remove_file(path).unwrap()),
        ("package/carrot-web", |path| fs::write(path, "x").unwrap()),
        ("package/manifest.json", |path| {
            fs::write(path, "{}").unwrap()
        }),
        ("release.json", |path| fs::write(path, "{}").unwrap()),
    ];
    for (name, change) in changes {
        host.deliver('a');
        // The recovery page looks at the same files where they were delivered.
        let package = host.delivery().join("package");
        verify::complete(&package).unwrap();
        change(&host.delivery().join(name));
        let intact = verify::complete(&package).is_ok();
        assert_eq!(intact, name == "release.json", "{name}");
        assert!(run(&host.store, None).is_err(), "{name}");
        assert_eq!(host.queued(), "", "{name}");
    }
}

#[test]
fn an_interrupted_first_start_is_tried_again_but_not_forever() {
    let host = Host::new();
    let build = host.deliver('a');
    run(&host.store, None).unwrap();
    for _ in 0..3 {
        assert_eq!(host.store.begin().unwrap(), Slot::Proposed);
        // The same delivery is still in progress, whoever asks.
        run(&host.store, None).unwrap();
        assert_eq!(host.queued(), "");
    }
    assert_eq!(host.store.begin().unwrap(), Slot::Good);
    // A new delivery starts with a clean record.
    let second = host.deliver('b');
    run(&host.store, None).unwrap();
    assert_ne!(second, build);
    for _ in 0..3 {
        assert_eq!(host.store.begin().unwrap(), Slot::Proposed);
    }
}

#[test]
fn a_rejected_release_is_only_given_up_when_another_one_works() {
    let host = Host::new();
    let first = host.deliver('a');
    let start = |build: &str, accepted| {
        run(&host.store, None).unwrap();
        assert!(host.queued().contains(build));
        assert_eq!(host.store.begin().unwrap(), Slot::Proposed);
        let selected = host.store.target(Slot::Proposed).unwrap().unwrap();
        let dir = host.store.check(&selected, Slot::Proposed).unwrap().dir;
        host.store.point(Slot::Proposed, &dir).unwrap();
        let slot = if accepted {
            Slot::Proposed
        } else {
            Slot::Bootstrap
        };
        host.store.accept(&selected, slot).unwrap();
    };
    // Only the recovery web answered: every launch may try the release again.
    start(&first, false);
    start(&first, true);
    let second = host.deliver('b');
    run(&host.store, None).unwrap();
    host.store.begin().unwrap();
    let selected = host.store.target(Slot::Proposed).unwrap().unwrap();
    let dir = host.store.check(&selected, Slot::Proposed).unwrap().dir;
    host.store.point(Slot::Proposed, &dir).unwrap();
    let good = host.store.target(Slot::Good).unwrap().unwrap();
    host.store.accept(&good, Slot::Good).unwrap();
    assert!(good.build == first && selected.build == second);
    run(&host.store, None).unwrap();
    assert_eq!(host.queued(), "");
}

#[test]
fn an_unlisted_image_does_not_stop_a_release() {
    let host = Host::new();
    host.deliver('a');
    let read = |name| fs::read(host.delivery().join(name)).unwrap();
    // This PC is no image of the list, and has no version either.
    let format =
        contract::verify_approval(&read("release.json"), &read("package/manifest.json"), true);
    assert_eq!(format.unwrap(), 2);
}

#[test]
fn a_damaged_recovery_copy_does_not_block_a_verified_update() {
    let host = Host::new();
    let first = host.deliver('a');
    run(&host.store, None).unwrap();
    assert!(host.queued().contains(&first));
    let rescue = host.root.join("bootstrap/7000/static/intro.html");
    fs::write(&rescue, "damaged").unwrap();
    let second = host.deliver('b');
    run(&host.store, None).unwrap();
    assert!(host.queued().contains(&second));
    // The rescue copy is still only replaced by hand.
    assert_eq!(fs::read_to_string(rescue).unwrap(), "damaged");
}
