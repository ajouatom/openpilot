//! Hand requests to manager and the launcher. Recheck engagement under the native lock,
//! except for the plain reboot and power off, which the user may always confirm.
use super::{
    Params, WriteError,
    storage::{lock, version},
};
use crate::{Directory, ReadError, transfer::Staged};
use rustix::{
    fs::{AtFlags, unlinkat},
    time::{ClockId, clock_gettime},
};
use std::{
    hash::{DefaultHasher, Hash, Hasher},
    io::Write,
    os::unix::fs::MetadataExt,
    path::{Path, PathBuf},
};

const REBOOT: &str = "DoReboot";
const SHUTDOWN: &str = "DoShutdown";
const UNINSTALL: &str = "DoUninstall";
const CYCLE: &str = "OnroadCycleRequested";
const GPU_FAILED: &str = "UsbGpuStartupFailed";
const MARKER: &str = "rebuild_all.request";
const CAMERA: &str = "CalibrationParams";
const LEARNED: [&str; 5] = [
    CAMERA,
    "LiveTorqueParameters",
    "LiveParameters",
    "LiveParametersV2",
    "LiveDelay",
];

#[derive(Debug, Clone, Copy, Hash, PartialEq, Eq)]
pub enum Kind {
    Reboot,
    /// Part of an update or a model build. It never interrupts driving assistance.
    IdleReboot,
    Shutdown,
    Rebuild,
    Calibration,
    CameraCalibration,
    /// The launcher asks once more on the device's screen before it erases anything.
    Uninstall,
    /// The driving processes start again and give a failed USB GPU another chance.
    GpuCycle,
}

impl Kind {
    /// The user may restart or switch off the device at any time, also while driving
    /// and when that state cannot be read.
    pub fn always_allowed(self) -> bool {
        matches!(self, Self::Reboot | Self::Shutdown)
    }
}

/// Counts published changes. A manager request does not confirm device execution.
#[derive(Debug, Default, PartialEq, Eq)]
pub struct Outcome {
    pub applied: u32,
    pub requested: bool,
}

#[derive(Debug, PartialEq, Eq)]
pub struct Failure {
    pub error: WriteError,
    pub applied: u32,
    pub requested: bool,
}

pub struct Plan<'a> {
    params: &'a Params,
    data: PathBuf,
    kind: Kind,
    revision: String,
    count: u32,
}

struct Snapshot {
    revision: String,
    remove: Vec<ResetFiles>,
    rebuild_dir: Option<Directory>,
}

fn identity(dir: &Directory) -> Result<(u64, u64), ReadError> {
    let meta = dir.0.metadata()?;
    Ok((meta.dev(), meta.ino()))
}

// Pin each approved directory until unlink and readback have both completed.
struct ResetFiles {
    dir: Directory,
    scope: &'static [&'static str],
    present: Vec<&'static str>,
}

impl ResetFiles {
    fn inspect(
        dir: Directory,
        scope: &'static [&'static str],
        hash: &mut DefaultHasher,
    ) -> Result<Self, ReadError> {
        identity(&dir)?.hash(hash);
        let mut present = Vec::new();
        for &key in scope {
            match dir.read_with_metadata(key, 512 * 1024) {
                Ok((bytes, meta)) => {
                    (key, version(&meta, &bytes)).hash(hash);
                    present.push(key);
                }
                Err(ReadError::MissingFile) => (),
                Err(error) => return Err(error),
            }
        }
        Ok(Self {
            dir,
            scope,
            present,
        })
    }

    fn clear(self, outcome: &mut Outcome) -> Result<(), WriteError> {
        for key in self.present {
            unlinkat(&self.dir.0, key, AtFlags::empty()).map_err(ReadError::from)?;
            outcome.applied += 1;
        }
        self.dir.0.sync_all().map_err(ReadError::from)?;
        for &key in self.scope {
            match self.dir.open_regular(key) {
                Err(ReadError::MissingFile) => (),
                Ok(_) => return Err(WriteError::Conflict),
                Err(error) => return Err(error.into()),
            }
        }
        Ok(())
    }
}

fn snapshot(params: &Params, data: &Path, kind: Kind) -> Result<Snapshot, WriteError> {
    let mut hash = DefaultHasher::new();
    (kind, identity(&params.0)?).hash(&mut hash);
    for key in [REBOOT, SHUTDOWN, UNINSTALL]
        .into_iter()
        .chain(matches!(kind, Kind::Calibration | Kind::GpuCycle).then_some(CYCLE))
    {
        match params.value_with_metadata(key, 1) {
            Err(ReadError::MissingKey) => None,
            Ok((bytes, meta)) if bytes == b"0" => Some(version(&meta, &bytes)),
            Ok((bytes, _)) if bytes == b"1" => return Err(WriteError::Conflict),
            _ => return Err(WriteError::Unavailable),
        }
        .hash(&mut hash);
    }

    let mut remove = Vec::new();
    let scope: &[&str] = match kind {
        Kind::Calibration => &LEARNED,
        Kind::CameraCalibration => &[CAMERA],
        Kind::GpuCycle => &[GPU_FAILED],
        _ => &[],
    };
    if !scope.is_empty() {
        // Only the original Tools command also covered a separate d_tmp.
        // Never scan the native .tmp_* directories or follow a sibling link.
        if kind == Kind::CameraCalibration && params.2.as_ref() == "d" {
            match params.1.child(Path::new("d_tmp")) {
                Ok(tmp) if identity(&tmp)? != identity(&params.0)? => {
                    remove.push(ResetFiles::inspect(tmp, scope, &mut hash)?);
                }
                Ok(_) | Err(ReadError::MissingFile) => (),
                Err(error) => return Err(error.into()),
            }
        }
        let Params(namespace, ..) = params;
        let pinned = Directory(namespace.0.try_clone().map_err(ReadError::from)?);
        remove.push(ResetFiles::inspect(pinned, scope, &mut hash)?);
    }
    let rebuild_dir = if kind == Kind::Rebuild {
        let dir = Directory::open(data)?;
        identity(&dir)?.hash(&mut hash);
        match dir.open_regular(MARKER) {
            Err(ReadError::MissingFile) => Some(dir),
            Ok(_) => return Err(WriteError::Conflict),
            Err(error) => return Err(error.into()),
        }
    } else {
        None
    };
    Ok(Snapshot {
        revision: format!("{:016x}", hash.finish()),
        remove,
        rebuild_dir,
    })
}

pub fn preview<'a>(params: &'a Params, data: &Path, kind: Kind) -> Result<Plan<'a>, WriteError> {
    let state = snapshot(params, data, kind)?;
    Ok(Plan {
        params,
        data: data.to_owned(),
        kind,
        revision: state.revision,
        count: state
            .remove
            .iter()
            .map(|files| files.present.len() as u32)
            .sum::<u32>()
            + match kind {
                Kind::Rebuild | Kind::Calibration => 2,
                _ => 1,
            },
    })
}

impl Plan<'_> {
    pub fn revision(&self) -> String {
        self.revision.clone()
    }

    pub fn count(&self) -> u32 {
        self.count
    }

    pub fn apply(self) -> Result<Outcome, Failure> {
        let mut outcome = Outcome::default();
        let result = (|| {
            let _guard = lock(&self.params.1)?;
            let state = snapshot(self.params, &self.data, self.kind)?;
            if state.revision != self.revision {
                return Err(WriteError::Conflict);
            }
            state.commit(self.params, self.kind, &mut outcome)
        })();
        match result {
            Ok(()) => Ok(outcome),
            Err(error) => Err(Failure {
                error,
                applied: outcome.applied,
                requested: outcome.requested,
            }),
        }
    }
}

fn stage_flag<'a>(params: &'a Params, key: &'static str) -> Result<Staged<'a>, ReadError> {
    let mut staged = Staged::for_batch(&params.1, key)?;
    staged.file.write_all(b"1")?;
    staged.file.sync_all()?;
    Ok(staged)
}

fn publish_flag(
    params: &Params,
    flag: Staged<'_>,
    last: bool,
    outcome: &mut Outcome,
) -> Result<(), ReadError> {
    let key = flag.name;
    flag.move_to(&params.0)?;
    // The manager can already see the request, even if directory sync fails.
    outcome.applied += 1;
    outcome.requested = last;
    let Params(namespace, ..) = params;
    namespace.0.sync_all()?;
    if params.value(key, 1)? != b"1" {
        return Err(ReadError::Malformed);
    }
    Ok(())
}

fn ensure_allowed(params: &Params, kind: Kind) -> Result<(), WriteError> {
    if kind.always_allowed() {
        return Ok(());
    }
    match params.value("IsEngaged", 1)?.as_slice() {
        b"0" => Ok(()),
        b"1" => Err(WriteError::Forbidden),
        _ => Err(WriteError::Unavailable),
    }
}

fn publish_marker(
    dir: &Directory,
    params: &Params,
    kind: Kind,
    outcome: &mut Outcome,
) -> Result<(), WriteError> {
    let now = clock_gettime(ClockId::Monotonic);
    let stamp = format!("{}.{:09}\n", now.tv_sec, now.tv_nsec);
    let mut staged = Staged::new(dir, MARKER).map_err(ReadError::from)?;
    staged
        .file
        .write_all(stamp.as_bytes())
        .map_err(ReadError::from)?;
    staged.file.sync_all().map_err(ReadError::from)?;
    let inode = staged.file.metadata().map_err(ReadError::from)?.ino();
    ensure_allowed(params, kind)?;
    match staged.publish(false) {
        Ok(true) => outcome.applied += 1,
        Ok(false) => return Err(WriteError::Conflict),
        Err(_) => {
            // The link can already be visible if temp cleanup or directory sync failed.
            if dir
                .open_regular(MARKER)
                .is_ok_and(|(_, meta)| meta.ino() == inode)
            {
                outcome.applied += 1;
            }
            return Err(WriteError::Unavailable);
        }
    }
    if dir.read(MARKER, 64)? != stamp.as_bytes() {
        return Err(WriteError::Conflict);
    }
    Ok(())
}

impl Snapshot {
    fn commit(self, params: &Params, kind: Kind, outcome: &mut Outcome) -> Result<(), WriteError> {
        // Prepare all Params writes before touching learned data or the launcher.
        let action = stage_flag(
            params,
            match kind {
                Kind::Shutdown => SHUTDOWN,
                Kind::Uninstall => UNINSTALL,
                Kind::GpuCycle => CYCLE,
                _ => REBOOT,
            },
        )?;
        let cycle = (kind == Kind::Calibration)
            .then(|| stage_flag(params, CYCLE))
            .transpose()?;
        for files in self.remove {
            ensure_allowed(params, kind)?;
            files.clear(outcome)?;
        }
        if let Some(cycle) = cycle {
            publish_flag(params, cycle, false, outcome)?;
        }
        if let Some(dir) = self.rebuild_dir {
            publish_marker(&dir, params, kind, outcome)?;
        }
        ensure_allowed(params, kind)?;
        publish_flag(params, action, true, outcome)?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::{fs, os::unix::fs::symlink};

    struct Fixture {
        data: PathBuf,
        params: Params,
    }

    impl Fixture {
        fn new() -> Self {
            let data = std::env::temp_dir()
                .join(format!("carrot-power-{:016x}", getrandom::u64().unwrap()));
            fs::create_dir(&data).unwrap();
            let root = data.join("params");
            fs::create_dir_all(root.join("d")).unwrap();
            let params = Params::open(&root, "d").unwrap();
            let fixture = Self { data, params };
            fs::write(fixture.key("IsEngaged"), b"0").unwrap();
            fixture
        }

        fn key(&self, key: &str) -> PathBuf {
            self.data.join("params/d").join(key)
        }

        fn plan(&self, kind: Kind) -> Plan<'_> {
            preview(&self.params, &self.data, kind).unwrap()
        }
    }

    impl Drop for Fixture {
        fn drop(&mut self) {
            fs::remove_dir_all(&self.data).unwrap();
        }
    }

    #[test]
    fn only_one_manager_request_can_win() {
        for (kind, key, other) in [
            (Kind::Reboot, REBOOT, SHUTDOWN),
            (Kind::IdleReboot, REBOOT, SHUTDOWN),
            (Kind::Shutdown, SHUTDOWN, REBOOT),
            (Kind::Uninstall, UNINSTALL, REBOOT),
        ] {
            let f = Fixture::new();
            fs::write(f.key(key), b"0").unwrap();
            let stale = f.plan(Kind::Rebuild);
            let plan = f.plan(kind);
            assert_eq!(plan.count(), 1);
            assert_eq!(
                plan.apply().unwrap(),
                Outcome {
                    applied: 1,
                    requested: true
                }
            );
            assert_eq!(fs::read(f.key(key)).unwrap(), b"1");
            assert!(!f.key(other).exists());
            assert_eq!(stale.apply().unwrap_err().error, WriteError::Conflict);
            assert!(!f.data.join(MARKER).exists());
        }
    }

    #[test]
    fn engagement_is_checked_again_before_mutation() {
        for kind in [
            Kind::IdleReboot,
            Kind::Rebuild,
            Kind::Calibration,
            Kind::CameraCalibration,
            Kind::Uninstall,
            Kind::GpuCycle,
        ] {
            let f = Fixture::new();
            fs::write(f.key(LEARNED[0]), b"keep").unwrap();
            for (value, error) in [
                (Some("1"), WriteError::Forbidden),
                (Some("x"), WriteError::Unavailable),
                (None, WriteError::Unavailable),
            ] {
                fs::write(f.key("IsEngaged"), b"0").unwrap();
                let plan = f.plan(kind);
                if let Some(value) = value {
                    fs::write(f.key("IsEngaged"), value).unwrap();
                } else {
                    fs::remove_file(f.key("IsEngaged")).unwrap();
                }
                assert_eq!(
                    plan.apply().unwrap_err(),
                    Failure {
                        error,
                        applied: 0,
                        requested: false
                    }
                );
            }
            assert_eq!(fs::read(f.key(LEARNED[0])).unwrap(), b"keep");
            for key in [CYCLE, REBOOT, SHUTDOWN, UNINSTALL] {
                assert!(!f.key(key).exists());
            }
            assert!(!f.data.join(MARKER).exists());
        }
    }

    #[test]
    fn a_confirmed_reboot_or_power_off_does_not_depend_on_engagement() {
        for (kind, key) in [(Kind::Reboot, REBOOT), (Kind::Shutdown, SHUTDOWN)] {
            for value in [Some("1"), Some("x"), None] {
                let f = Fixture::new();
                match value {
                    Some(value) => fs::write(f.key("IsEngaged"), value).unwrap(),
                    None => fs::remove_file(f.key("IsEngaged")).unwrap(),
                }
                assert!(f.plan(kind).apply().unwrap().requested);
                assert_eq!(fs::read(f.key(key)).unwrap(), b"1");
            }
        }
    }

    #[test]
    fn rebuild_respects_an_existing_marker_and_publishes_before_reboot() {
        let f = Fixture::new();
        let marker = f.data.join(MARKER);
        let plan = f.plan(Kind::Rebuild);
        fs::write(&marker, b"pending").unwrap();
        assert_eq!(plan.apply().unwrap_err().error, WriteError::Conflict);
        assert_eq!(fs::read(&marker).unwrap(), b"pending");
        assert!(!f.key(REBOOT).exists());
        fs::remove_file(&marker).unwrap();
        let plan = f.plan(Kind::Rebuild);
        assert_eq!(plan.count(), 2);
        assert_eq!(
            plan.apply().unwrap(),
            Outcome {
                applied: 2,
                requested: true
            }
        );
        let stamp = fs::read_to_string(marker).unwrap();
        assert!(
            stamp
                .strip_suffix('\n')
                .unwrap()
                .parse::<f64>()
                .unwrap()
                .is_finite()
        );
        assert_eq!(fs::read(f.key(REBOOT)).unwrap(), b"1");
    }

    #[test]
    fn calibration_revision_covers_replaced_and_new_keys() {
        let f = Fixture::new();
        fs::write(f.key(LEARNED[0]), b"first").unwrap();
        let stale = f.plan(Kind::Calibration);
        assert_eq!(stale.count(), 3);
        fs::write(f.key("temp"), b"first").unwrap();
        fs::rename(f.key("temp"), f.key(LEARNED[0])).unwrap();
        assert_eq!(stale.apply().unwrap_err().error, WriteError::Conflict);
        let stale = f.plan(Kind::Calibration);
        for key in &LEARNED[1..] {
            fs::write(f.key(key), [0, 255]).unwrap();
        }
        assert_eq!(stale.apply().unwrap_err().error, WriteError::Conflict);
        assert!(!f.key(CYCLE).exists() && !f.key(REBOOT).exists());
        fs::write(f.key("CarParamsPersistent"), b"keep").unwrap();
        let plan = f.plan(Kind::Calibration);
        assert_eq!(plan.count(), 7);
        assert_eq!(
            plan.apply().unwrap(),
            Outcome {
                applied: 7,
                requested: true
            }
        );
        assert!(LEARNED.iter().all(|key| !f.key(key).exists()));
        assert_eq!(fs::read(f.key("CarParamsPersistent")).unwrap(), b"keep");
        for key in [CYCLE, REBOOT] {
            assert_eq!(fs::read(f.key(key)).unwrap(), b"1");
        }
    }

    #[test]
    fn a_failed_gpu_gets_another_chance_without_a_reboot() {
        let f = Fixture::new();
        fs::write(f.key(CYCLE), b"0").unwrap();
        fs::write(f.key(GPU_FAILED), b"1").unwrap();
        fs::write(f.key(CAMERA), b"keep").unwrap();
        let plan = f.plan(Kind::GpuCycle);
        assert_eq!(plan.count(), 2);
        assert_eq!(
            plan.apply().unwrap(),
            Outcome {
                applied: 2,
                requested: true
            }
        );
        assert!(!f.key(GPU_FAILED).exists() && !f.key(REBOOT).exists());
        assert_eq!(fs::read(f.key(CYCLE)).unwrap(), b"1");
        assert_eq!(fs::read(f.key(CAMERA)).unwrap(), b"keep");
        // The first request is still open.
        assert!(matches!(
            preview(&f.params, &f.data, Kind::GpuCycle),
            Err(WriteError::Conflict)
        ));
    }

    #[test]
    fn camera_reset_respects_the_native_namespace_and_legacy_directory() {
        let f = Fixture::new();
        let root = f.data.join("params");
        let active = root.join(".tmp_native");
        fs::rename(root.join("d"), &active).unwrap();
        symlink(&active, root.join("d")).unwrap();
        let params = Params::open(&root, "d").unwrap();
        let reset = || preview(&params, &f.data, Kind::CameraCalibration);
        fs::write(f.key(CAMERA), b"active").unwrap();
        let old = reset().unwrap();
        let tmp = root.join("d_tmp");
        fs::create_dir(&tmp).unwrap();
        fs::write(tmp.join(CAMERA), b"cached").unwrap();
        assert_eq!(old.apply().unwrap_err().error, WriteError::Conflict);
        assert!(!f.key(REBOOT).exists());

        let other = root.join("test");
        fs::create_dir(&other).unwrap();
        fs::write(other.join("IsEngaged"), b"0").unwrap();
        fs::write(other.join(CAMERA), b"independent").unwrap();
        let isolated = Params::open(&root, "test").unwrap();
        let plan = preview(&isolated, &f.data, Kind::CameraCalibration).unwrap();
        assert_eq!(plan.apply().unwrap().applied, 2);
        assert_eq!(fs::read(tmp.join(CAMERA)).unwrap(), b"cached");
        assert_eq!(fs::read(f.key(CAMERA)).unwrap(), b"active");

        fs::rename(&tmp, root.join("old")).unwrap();
        symlink(root.join("old"), &tmp).unwrap();
        assert!(matches!(reset(), Err(WriteError::Unavailable)));
        assert_eq!(fs::read(f.key(CAMERA)).unwrap(), b"active");
        assert!(!f.key(REBOOT).exists());
    }

    #[test]
    fn unsafe_inputs_and_partial_removal_never_trigger_reboot() {
        let f = Fixture::new();
        symlink(f.key("IsEngaged"), f.key(LEARNED[0])).unwrap();
        assert!(matches!(
            preview(&f.params, &f.data, Kind::Calibration),
            Err(WriteError::Unavailable)
        ));
        fs::remove_file(f.key(LEARNED[0])).unwrap();
        for key in &LEARNED[..2] {
            fs::write(f.key(key), b"value").unwrap();
        }
        // Simulate a failed second unlink after preflight, under the actual lock.
        let _guard = lock(&f.params.1).unwrap();
        let state = snapshot(&f.params, &f.data, Kind::Calibration).unwrap();
        fs::remove_file(f.key(LEARNED[1])).unwrap();
        fs::create_dir(f.key(LEARNED[1])).unwrap();
        let mut outcome = Outcome::default();
        assert_eq!(
            state.commit(&f.params, Kind::Calibration, &mut outcome),
            Err(WriteError::Unavailable)
        );
        assert_eq!(
            outcome,
            Outcome {
                applied: 1,
                requested: false
            }
        );
        assert!(!f.key(CYCLE).exists() && !f.key(REBOOT).exists());
    }
}
