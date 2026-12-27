//! Failures are remembered per boot. Writing the setting again (its file time
//! changes) forgets them.
use super::{failure, Result};
use serde_json::{json, Map, Value};
use std::{
    fs,
    io::Write,
    path::{Path, PathBuf},
    time::{Duration, Instant},
};

const MAX_FAILED_BOOTS: u64 = 3;
const MAX_DEVICE_DEATHS: u64 = 2;
/// After this long a power cut is not blamed on the renderer. Shorter than
/// carrot-wip's 300 s: in a car that powers the comma from the ignition every
/// short drive ends with a power cut while drawing.
const SURVIVED: Duration = Duration::from_secs(60);

type State = Map<String, Value>;

struct Paths {
    /// Gone after a reboot.
    boot: PathBuf,
    running: PathBuf,
    history: PathBuf,
}

pub(super) struct Failures {
    paths: Paths,
    boot: String,
    toggle: u64,
    forced: bool,
    first_drawn: Option<Instant>,
    marked: bool,
    survived: bool,
}

fn read(path: &Path) -> State {
    fs::read(path)
        .ok()
        .and_then(|bytes| serde_json::from_slice(&bytes).ok())
        .unwrap_or_default()
}

fn write(path: &Path, value: State, sync: bool) {
    let result = (|| {
        let parent = path.parent().unwrap_or(Path::new("/"));
        fs::create_dir_all(parent)?;
        let partial = path.with_extension("json.new");
        let mut file = fs::File::create(&partial)?;
        file.write_all(Value::Object(value).to_string().as_bytes())?;
        if sync {
            file.sync_all()?;
        }
        fs::rename(&partial, path)?;
        if sync {
            fs::File::open(parent)?.sync_all()?;
        }
        std::io::Result::Ok(())
    })();
    if let Err(error) = result {
        super::log(
            openpilot_logging::record::Level::Warning,
            format!("cannot write {}: {error}", path.display()),
        );
    }
}

fn number(state: &State, key: &str) -> u64 {
    state.get(key).and_then(Value::as_u64).unwrap_or(0)
}

impl Failures {
    pub fn new(params: &Path, forced: bool) -> Self {
        let store = std::env::var_os("CARROT_RUST_DIR")
            .map_or_else(|| PathBuf::from("/data/carrot_rust"), PathBuf::from);
        let boot = fs::read_to_string("/proc/sys/kernel/random/boot_id").unwrap_or_default();
        Self::at(
            Paths {
                boot: "/dev/shm/carrot-onroad.json".into(),
                running: "/dev/shm/carrot-onroad.running".into(),
                history: store.join("onroad_native.failures.json"),
            },
            boot.trim().into(),
            stamp(&params.join(super::PARAM)),
            forced,
        )
    }

    fn at(paths: Paths, boot: String, toggle: u64, forced: bool) -> Self {
        Self {
            paths,
            boot,
            toggle,
            forced,
            first_drawn: None,
            marked: false,
            survived: false,
        }
    }

    fn read(&self, path: &Path) -> State {
        let state = read(path);
        if state.get("toggle").and_then(Value::as_u64) == Some(self.toggle) {
            state
        } else {
            State::new()
        }
    }

    fn write_boot(&self, reason: &str, display_lost: bool) {
        let state = json!({"toggle": self.toggle, "failed": reason, "display_lost": display_lost});
        if let Value::Object(state) = state {
            write(&self.paths.boot, state, false);
        }
    }

    /// Mark this process as running, or tell why the renderer must not be tried.
    pub fn begin(&mut self) -> Result<()> {
        match fs::read_to_string(&self.paths.running) {
            Err(error) if error.kind() == std::io::ErrorKind::NotFound => {}
            other => {
                let pid = other.ok().and_then(|text| text.trim().parse::<u32>().ok());
                if let Some(pid) = pid.filter(|pid| *pid != std::process::id()) {
                    if Path::new(&format!("/proc/{pid}")).exists() {
                        return Err(failure(format!("process {pid} is already using it")));
                    }
                }
                // Ended without removing its mark: it crashed or was killed.
                self.record("the UI process died", true);
            }
        }
        let mut state = self.read(&self.paths.boot);
        if state.get("display_lost").and_then(Value::as_bool) == Some(true) {
            state.insert("display_lost".into(), false.into());
            write(&self.paths.boot, state.clone(), false);
            super::display::reset_lost();
        }
        if let Some(reason) = state.get("failed").and_then(Value::as_str) {
            return Err(failure(format!("failed earlier in this boot: {reason}")));
        }
        let mut history = self.read(&self.paths.history);
        let drawing = history
            .get("drawing")
            .and_then(Value::as_str)
            .map(str::to_owned);
        if let Some(boot) = drawing.filter(|boot| *boot != self.boot) {
            // The boot changed without the end mark: the whole device went off.
            let reason = "the device went off while it was drawing";
            history = self.died(history, &boot, reason);
            if !self.forced {
                self.write_boot(reason, false);
                return Err(failure(format!("{reason} in the last boot")));
            }
        }
        let last = history
            .get("reason")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_owned();
        let deaths = number(&history, "deaths");
        if deaths >= MAX_DEVICE_DEATHS && !self.forced {
            return Err(failure(format!(
                "the device went off {deaths} times: {last}"
            )));
        }
        let tried = history
            .get("tried")
            .and_then(Value::as_str)
            .map(str::to_owned);
        let failed = history
            .get("failed")
            .and_then(Value::as_str)
            .map(str::to_owned);
        let mut boots = number(&history, "boots");
        if tried.as_deref() != Some(self.boot.as_str()) && tried != failed {
            boots = 0; // The last boot that tried it ended without a failure.
        }
        if boots >= MAX_FAILED_BOOTS && !self.forced {
            return Err(failure(format!("failed in {boots} boots in a row: {last}")));
        }
        if tried.as_deref() != Some(self.boot.as_str()) {
            history.insert("toggle".into(), self.toggle.into());
            history.insert("tried".into(), self.boot.clone().into());
            history.insert("boots".into(), boots.into());
            write(&self.paths.history, history, false);
        }
        fs::write(&self.paths.running, std::process::id().to_string())
            .map_err(|error| failure(format!("cannot mark the process: {error}")))
    }

    fn died(&self, mut history: State, boot: &str, reason: &str) -> State {
        history.remove("drawing");
        if history.get("failed").and_then(Value::as_str) != Some(boot) {
            let boots = number(&history, "boots") + 1;
            history.insert("boots".into(), boots.into());
        }
        let deaths = number(&history, "deaths") + 1;
        history.insert("toggle".into(), self.toggle.into());
        history.insert("tried".into(), boot.into());
        history.insert("failed".into(), boot.into());
        history.insert("deaths".into(), deaths.into());
        history.insert("reason".into(), reason.into());
        write(&self.paths.history, history.clone(), true);
        history
    }

    /// Called right before taking the display and right after giving it back.
    /// Reaches the disk, so it outlives a device that goes off.
    pub fn drawing(&mut self, on: bool) {
        if on == self.marked || self.survived || self.boot.is_empty() {
            return;
        }
        if on {
            self.first_drawn.get_or_insert_with(Instant::now);
        }
        self.marked = on;
        let mut history = self.read(&self.paths.history);
        history.remove("drawing");
        if on {
            history.insert("toggle".into(), self.toggle.into());
            history.insert("drawing".into(), self.boot.clone().into());
        }
        write(&self.paths.history, history, true);
    }

    /// Called while drawing. Having lasted long enough clears the mark and the deaths.
    pub fn tick(&mut self) {
        let lasted = |start: Instant| start.elapsed() >= SURVIVED;
        if self.survived || !self.marked || !self.first_drawn.is_some_and(lasted) {
            return;
        }
        self.survived = true;
        self.marked = false;
        let mut history = self.read(&self.paths.history);
        history.remove("drawing");
        history.remove("deaths");
        write(&self.paths.history, history, false);
    }

    pub fn record(&mut self, reason: &str, display_lost: bool) {
        self.write_boot(reason, display_lost);
        let mut history = self.read(&self.paths.history);
        if history.get("drawing").and_then(Value::as_str) == Some(self.boot.as_str()) {
            history.remove("drawing");
        }
        self.marked = false;
        if history.get("failed").and_then(Value::as_str) != Some(self.boot.as_str()) {
            let boots = number(&history, "boots") + 1;
            history.insert("toggle".into(), self.toggle.into());
            history.insert("tried".into(), self.boot.clone().into());
            history.insert("failed".into(), self.boot.clone().into());
            history.insert("boots".into(), boots.into());
        }
        history.insert("reason".into(), reason.into());
        write(&self.paths.history, history, false);
        self.finish();
    }

    pub fn finish(&mut self) {
        self.drawing(false);
        // A missing mark is what is wanted.
        let _ = fs::remove_file(&self.paths.running);
    }
}

fn stamp(path: &Path) -> u64 {
    use std::os::unix::fs::MetadataExt;
    fs::metadata(path).map_or(0, |data| {
        u64::try_from(data.mtime()).unwrap_or(0) * 1000
            + u64::try_from(data.mtime_nsec()).unwrap_or(0) / 1_000_000
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    struct Device(tempfile::TempDir);
    impl Device {
        fn boot(&self, id: &str, toggle: u64) -> Failures {
            let file = |name: &str| self.0.path().join(name);
            let paths = Paths {
                boot: file("boot.json"),
                running: file("running"),
                history: file("history.json"),
            };
            Failures::at(paths, id.into(), toggle, false)
        }
        /// What a reboot leaves of /dev/shm.
        fn off(&self) {
            for name in ["boot.json", "running"] {
                let _ = fs::remove_file(self.0.path().join(name));
            }
        }
    }
    fn device() -> Device {
        Device(tempfile::tempdir().unwrap())
    }
    #[test]
    fn a_failure_ends_this_boot_and_three_boots_end_it_for_good() {
        let device = device();
        for boot in ["a", "b", "c"] {
            device.boot(boot, 1).begin().unwrap();
            device.boot(boot, 1).record("broken", false);
            assert!(device.boot(boot, 1).begin().is_err());
            device.off();
        }
        assert!(device.boot("d", 1).begin().is_err());
        // Choosing it again tries again.
        device.boot("d", 2).begin().unwrap();
    }
    #[test]
    fn a_boot_without_a_failure_starts_the_count_again() {
        let device = device();
        for boot in ["a", "b"] {
            device.boot(boot, 1).begin().unwrap();
            device.boot(boot, 1).record("broken", false);
            device.off();
        }
        let mut good = device.boot("c", 1);
        good.begin().unwrap();
        good.finish();
        device.off();
        for boot in ["d", "e", "f"] {
            device.boot(boot, 1).begin().unwrap();
            device.boot(boot, 1).record("broken", false);
            device.off();
        }
        assert!(device.boot("g", 1).begin().is_err());
    }
    #[test]
    fn a_device_that_goes_off_while_drawing_uses_the_legacy_screen_next() {
        let device = device();
        for (first, next) in [("a", "b"), ("c", "d")] {
            let mut drawing = device.boot(first, 1);
            drawing.begin().unwrap();
            drawing.drawing(true);
            device.off();
            assert!(device.boot(next, 1).begin().is_err());
            device.off();
        }
        assert!(device.boot("e", 1).begin().is_err());
    }
    #[test]
    fn giving_the_display_back_is_not_a_death() {
        let device = device();
        let mut drawing = device.boot("a", 1);
        drawing.begin().unwrap();
        drawing.drawing(true);
        drawing.drawing(false);
        device.off();
        device.boot("b", 1).begin().unwrap();
    }
    #[test]
    fn a_process_that_died_counts_as_a_failure() {
        let device = device();
        device.boot("a", 1).begin().unwrap();
        fs::write(device.0.path().join("running"), "4294967294").unwrap();
        assert!(device.boot("a", 1).begin().is_err());
        assert!(!device.0.path().join("running").exists());
    }
}
