use crate::{
    worker::{Info, Input, Metadata},
    Error,
};
mod frame;
mod protocol;
use protocol::Responses;
use rustix::process::{kill_process, Pid, Signal};
use std::{
    io::Write,
    path::{Path, PathBuf},
    process::{Child, Command, Stdio},
    sync::{
        atomic::{AtomicBool, AtomicUsize, Ordering},
        Arc,
    },
    thread,
    time::{Duration, Instant},
};

pub struct Frame<'a> {
    pub main: &'a [u8],
    pub extra: &'a [u8],
    pub transforms: [[f32; 9]; 2],
    pub inputs: &'a [f32],
}
/// Killed workers that have not exited yet: a blocked kernel USB call can
/// outlive SIGKILL. No other worker may open the eGPU meanwhile.
static RETIRING: AtomicUsize = AtomicUsize::new(0);
/// How long the frame thread waits for a killed worker.
const KILL_WAIT: Duration = Duration::from_millis(100);
/// How long a healthy worker may take to release the eGPU after SIGTERM.
const STOP_WAIT: Duration = Duration::from_secs(2);

pub struct Client {
    /// None once stopped; a worker that will not exit is left to `egpu-reap`.
    child: Option<Child>,
    responses: Responses,
    shared: tempfile::NamedTempFile,
    progress: Option<tempfile::NamedTempFile>,
    pub info: Info,
    // Transforms, controls and optional navigation up to the first camera plane.
    input_prefix: Vec<u8>,
    map_dirty: bool,
    output: Vec<u8>,
    values: Vec<f32>,
    first: bool,
    failed: bool,
    cancelled: Arc<AtomicBool>,
    /// carrot's own precompiled_worker.py (pinned tinygrad USB+AMD runtime)
    /// instead of the Rust native worker: on inference, a zero means the
    /// worker held the previous output for this cycle.
    python: bool,
}

/// The original carrot eGPU worker for an artifact installed from carrot's
/// precompiled catalog (model.pkl + installed.json + runtime-<sha>). The Rust
/// native runtime never ran on a real eGPU (IONIQ 9 / comma four failed in it
/// while the same user's eGPU worked on carrot-wip), so the original path is
/// used unless USBGPU_NATIVE_WORKER=1.
pub(crate) fn python_worker(worker: &Path, model: &Path) -> Option<(PathBuf, PathBuf)> {
    if crate::model_delivery::precompiled::native_worker_forced() {
        return None;
    }
    let directory = model.parent()?;
    let installed: serde_json::Value =
        serde_json::from_slice(&std::fs::read(directory.join("installed.json")).ok()?).ok()?;
    let runtime = installed["runtime_directory"].as_str()?;
    if !directory.join(runtime).is_dir() {
        return None;
    }
    // worker = <repo>/rust/bin/openpilot-usbgpu-worker
    let repository = worker.parent()?.parent()?.parent()?.to_path_buf();
    let script = repository.join("openpilot/selfdrive/modeld/precompiled_worker.py");
    script.is_file().then_some((script, repository))
}

fn worker_command(worker: &Path, model: &Path) -> (Command, bool) {
    match python_worker(worker, model) {
        Some((script, repository)) => {
            // Loaded in the background while driving (carrot loads it before
            // modeld runs): on the 3.5 GiB comma four the kernel must kill this
            // worker first, never a driving process, if memory runs out.
            let mut command = Command::new("sh");
            command.args([
                "-c",
                "echo 1000 > /proc/self/oom_score_adj 2>/dev/null; exec \"$0\" \"$@\"",
                "python3",
            ]);
            let mut path = std::ffi::OsString::from(repository.join("pydeps"));
            path.push(":");
            path.push(&repository);
            if let Some(existing) = std::env::var_os("PYTHONPATH").filter(|v| !v.is_empty()) {
                path.push(":");
                path.push(existing);
            }
            command
                .arg(script)
                .env("PYTHONPATH", path)
                .env(
                    "USBGPU_FRAME_BRIDGE",
                    worker.with_file_name("libcarrot_egpu.so"),
                )
                .current_dir(&repository);
            (command, true)
        }
        None => (Command::new(worker), false),
    }
}

pub const LOAD_INACTIVITY: Duration = Duration::from_secs(110);
pub const MAX_LOAD: Duration = Duration::from_secs(240);

pub struct Launch<'a> {
    pub worker: &'a Path,
    pub model: &'a Path,
    pub camera: [u32; 2],
    pub timeout: Duration,
    pub cancelled: Arc<AtomicBool>,
}

fn validate(info: &Info, camera: [u32; 2]) -> Result<(), Error> {
    let mut inputs = info
        .layout
        .iter()
        .filter(|(name, _)| {
            matches!(
                name.as_str(),
                "desire" | "traffic_convention" | "action_t" | "navigation" | "nav_map"
            )
        })
        .collect::<Vec<_>>();
    inputs.sort_by_key(|(_, view)| view.offset);
    let metadata = Metadata {
        model_sha256: String::new(),
        checkpoint: info.checkpoint.clone(),
        output_count: info.output_count,
        output_slices: info.output_slices.clone(),
        inputs: inputs
            .into_iter()
            .map(|(name, view)| Input {
                name: name.clone(),
                shape: view.shape.clone(),
            })
            .collect(),
    };
    let [width, height] = camera;
    let plane_bytes = usize::try_from(
        width.next_multiple_of(128)
            * (height.next_multiple_of(32) + (height / 2).next_multiple_of(16)),
    )
    .map_err(|_| Error::Contract("worker camera size overflow"))?;
    let expected = if info.frame_size == plane_bytes {
        Info::new(metadata, camera)?
    } else {
        Info::local(metadata, camera)?
    };
    if &expected != info {
        return Err(Error::Contract("worker ready layout mismatch"));
    }
    Ok(())
}

impl Client {
    pub fn load(worker: &Path, model: &Path, camera: [u32; 2]) -> Result<Self, Error> {
        Self::launch(Launch {
            worker,
            model,
            camera,
            timeout: LOAD_INACTIVITY,
            cancelled: Arc::new(AtomicBool::new(false)),
        })
    }
    pub fn launch(launch: Launch<'_>) -> Result<Self, Error> {
        Self::start(launch, None, false)
    }

    pub fn launch_with_assets(
        launch: Launch<'_>,
        binding: &crate::worker_artifact::Binding,
    ) -> Result<Self, Error> {
        Self::start(launch, Some(binding), false)
    }

    /// Background recovery must never allocate or probe the internal QCOM GPU.
    pub fn launch_recovery_with_assets(
        launch: Launch<'_>,
        binding: &crate::worker_artifact::Binding,
    ) -> Result<Self, Error> {
        Self::start(launch, Some(binding), true)
    }

    fn start(
        launch: Launch<'_>,
        binding: Option<&crate::worker_artifact::Binding>,
        recovery: bool,
    ) -> Result<Self, Error> {
        let (mut command, python) = worker_command(launch.worker, launch.model);
        if let Some(binding) = binding {
            command
                .env("USBGPU_ASSETS_ROOT", binding.root())
                .env("USBGPU_ASSETS_MANIFEST_SHA256", binding.manifest_sha256());
        }
        if recovery {
            command.env("USBGPU_AMD_ONLY", "1");
        }
        Self::from_command(command, launch, python, recovery)
    }

    pub fn reset(&mut self) -> Result<(), Error> {
        if self.failed {
            return Err(Error::Contract("model worker stopped after failure"));
        }
        let result = (|| {
            self.child
                .as_mut()
                .and_then(|child| child.stdin.as_mut())
                .ok_or(Error::Contract("missing worker input"))?
                .write_all(b"z")?;
            self.responses.receive_reset(self.python, &self.cancelled)?;
            self.input_prefix.fill(0);
            self.map_dirty = true;
            self.output.fill(0);
            self.values.fill(0.0);
            Ok(())
        })();
        let result = result.map_err(|error| self.capture_failure(error));
        if result.is_err() {
            self.failed = true;
            self.stop();
        }
        result
    }
    pub fn load_command(command: Command, model: &Path, camera: [u32; 2]) -> Result<Self, Error> {
        Self::from_command(
            command,
            Launch {
                worker: Path::new(""),
                model,
                camera,
                timeout: LOAD_INACTIVITY,
                cancelled: Arc::new(AtomicBool::new(false)),
            },
            false,
            false,
        )
    }
    fn from_command(
        mut command: Command,
        launch: Launch<'_>,
        python: bool,
        recovery: bool,
    ) -> Result<Self, Error> {
        let Launch {
            model,
            camera,
            timeout,
            cancelled,
            ..
        } = launch;
        if RETIRING.load(Ordering::Acquire) > 0 {
            return Err(Error::Contract("previous eGPU worker is still exiting"));
        }
        let shared = tempfile::NamedTempFile::new()?;
        let progress = tempfile::NamedTempFile::new().ok();
        if let Some(progress) = &progress {
            command.env("USBGPU_PROGRESS_PATH", progress.path());
        } else {
            command.env_remove("USBGPU_PROGRESS_PATH");
        }
        command
            .arg(model)
            .arg(shared.path())
            .args(camera.map(|dimension| dimension.to_string()));
        if python && recovery {
            command.arg("--recovery");
        }
        let mut child = command
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .spawn()?;
        let mut client = Self {
            responses: Responses::new(
                child
                    .stdout
                    .take()
                    .ok_or(Error::Contract("missing worker output"))?,
            ),
            child: Some(child),
            shared,
            progress,
            info: Info::default(),
            input_prefix: Vec::new(),
            map_dirty: true,
            output: Vec::new(),
            values: Vec::new(),
            first: true,
            // Until it is loaded there is nothing to release: kill at once.
            failed: true,
            cancelled,
            python,
        };
        if python {
            eprintln!("eGPU worker: carrot precompiled_worker.py (pinned tinygrad runtime)");
        }
        let limit = if timeout == LOAD_INACTIVITY {
            MAX_LOAD
        } else {
            timeout
        };
        let response = client
            .responses
            .receive_bounded(timeout, limit, &client.cancelled, || {
                client
                    .progress
                    .as_ref()
                    .and_then(|file| crate::worker_progress::upload_generation(file.path()))
            });
        let info: Info = match response {
            Ok(line) => serde_json::from_slice(line)?,
            Err(error) => return Err(client.capture_failure(error)),
        };
        validate(&info, camera)?;
        if client.shared.as_file().metadata()?.len() != info.size as u64 {
            return Err(Error::Contract("worker shared file length mismatch"));
        }
        client.input_prefix = vec![0; info.layout["img"].offset];
        client.output = vec![0; info.output_count * 4];
        client.values = vec![0.0; info.output_count];
        client.info = info;
        client.failed = false;
        Ok(client)
    }
    pub fn run(&mut self, frame: Frame<'_>) -> Result<&[f32], Error> {
        self.run_with_prepare(frame, false)?
            .ok_or(Error::Contract("model worker omitted inference output"))
    }
    pub fn run_with_prepare(
        &mut self,
        frame: Frame<'_>,
        prepare_only: bool,
    ) -> Result<Option<&[f32]>, Error> {
        if self.failed {
            return Err(Error::Contract("model worker stopped after failure"));
        }
        match self.run_inner(frame, prepare_only) {
            Ok(true) => Ok(Some(&self.values)),
            Ok(false) => Ok(None),
            Err(error) => {
                let error = self.capture_failure(error);
                self.failed = true;
                self.stop();
                Err(error)
            }
        }
    }
    /// The eGPU is given up: nothing waits for a clean end of its worker,
    /// whatever made it unusable.
    pub fn kill(mut self) {
        self.failed = true;
    }
    pub fn alive(&mut self) -> bool {
        self.child
            .as_mut()
            .is_some_and(|child| matches!(child.try_wait(), Ok(None)))
    }
    pub fn pid(&self) -> Option<u32> {
        self.child.as_ref().map(Child::id)
    }
    pub fn raw_output(&self) -> &[u8] {
        &self.output
    }
    fn capture_failure(&self, error: Error) -> Error {
        if matches!(error, Error::Cancelled) {
            return error;
        }
        Error::Worker {
            source: Box::new(error),
            progress: crate::worker_progress::snapshot(
                self.progress
                    .as_ref()
                    .map_or(Path::new(""), |file| file.path()),
                self.child.as_ref().map_or(0, Child::id),
                Path::new("/proc"),
            ),
        }
    }
    fn stop(&mut self) {
        self.stop_when(|child| matches!(child.try_wait(), Ok(Some(_))));
    }
    fn stop_when(&mut self, exited: impl Fn(&mut Child) -> bool) {
        let Some(mut child) = self.child.take() else {
            return;
        };
        if exited(&mut child) {
            return;
        }
        // A failed worker has no GPU state worth releasing: the internal model
        // must not wait for its cleanup (carrot fec410988).
        let wait = if self.failed {
            let _ = child.kill();
            KILL_WAIT
        } else {
            if let Some(pid) = i32::try_from(child.id()).ok().and_then(Pid::from_raw) {
                let _ = kill_process(pid, Signal::TERM);
            }
            STOP_WAIT
        };
        let started = Instant::now();
        while started.elapsed() < wait {
            if exited(&mut child) {
                return;
            }
            thread::sleep(Duration::from_millis(5));
        }
        let _ = child.kill();
        RETIRING.fetch_add(1, Ordering::AcqRel);
        // If this thread cannot start, the count stays up and the eGPU stays off.
        let _ = thread::Builder::new()
            .name("egpu-reap".into())
            .spawn(move || {
                if child.wait().is_ok() {
                    RETIRING.fetch_sub(1, Ordering::AcqRel);
                }
            });
    }
}
impl Drop for Client {
    fn drop(&mut self) {
        self.stop();
    }
}

#[cfg(test)]
mod worker_choice_tests {
    use super::python_worker;
    use std::fs;

    #[test]
    fn carrot_precompiled_installs_use_carrots_worker() {
        let root = tempfile::tempdir().unwrap();
        let repository = root.path().join("openpilot");
        let worker = repository.join("rust/bin/openpilot-usbgpu-worker");
        let script = repository.join("openpilot/selfdrive/modeld/precompiled_worker.py");
        fs::create_dir_all(worker.parent().unwrap()).unwrap();
        fs::create_dir_all(script.parent().unwrap()).unwrap();
        fs::write(&script, "").unwrap();
        let installed = root.path().join("models/precompiled/abc");
        fs::create_dir_all(installed.join("runtime-0123456789abcdef")).unwrap();
        fs::write(
            installed.join("installed.json"),
            r#"{"runtime_directory":"runtime-0123456789abcdef"}"#,
        )
        .unwrap();
        let model = installed.join("model.pkl");
        let (chosen, repo) = python_worker(&worker, &model).expect("carrot worker");
        assert_eq!(chosen, script);
        assert_eq!(repo, repository);
        // Without the extracted runtime (or for a native/local artifact) the
        // Rust worker stays in use.
        fs::remove_dir(installed.join("runtime-0123456789abcdef")).unwrap();
        assert!(python_worker(&worker, &model).is_none());
    }
}

/// carrot's `test_egpu_failure_containment.py` with real worker processes.
#[cfg(test)]
mod stall_tests {
    use super::*;

    const CAMERA: [u32; 2] = [1344, 760];

    /// A worker that answers its first frame after `first` and then runs
    /// `then` for every later one.
    fn worker(first: &str, then: &str) -> Client {
        let input = |name: &str, shape| Input {
            name: name.into(),
            shape,
        };
        let info = Info::new(
            Metadata {
                model_sha256: String::new(),
                checkpoint: "test".into(),
                inputs: vec![
                    input("desire", vec![8]),
                    input("traffic_convention", vec![1, 2]),
                    input("action_t", vec![1, 2]),
                ],
                output_count: 1,
                output_slices: [("outputs".into(), [Some(0), Some(1), None])].into(),
            },
            CAMERA,
        )
        .unwrap();
        // $1 model, $2 shared file.
        let script = format!(
            r#"truncate -s {} "$2"; printf '%s\n' "$INFO"
            dd bs=1 count=1 >/dev/null 2>&1; {first}; echo 1
            while [ -n "$(dd bs=1 count=1 2>/dev/null)" ]; do {then}; done"#,
            info.size
        );
        let mut command = Command::new("sh");
        command
            .args(["-c", &script, "sh"])
            .env("INFO", serde_json::to_string(&info).unwrap());
        Client::load_command(command, Path::new("model"), CAMERA).unwrap()
    }

    fn run(client: &mut Client) -> (Result<f32, Error>, Duration) {
        let plane = vec![0; client.info.frame_size];
        let started = Instant::now();
        let result = client
            .run(Frame {
                main: &plane,
                extra: &plane,
                transforms: [[0.; 9]; 2],
                inputs: &[0.; 12],
            })
            .map(|values| values[0]);
        (result, started.elapsed())
    }

    /// One test: RETIRING is shared by every worker of the process.
    #[test]
    fn a_failed_worker_gives_the_frame_thread_back_quickly() {
        // The first inference keeps its own, longer budget.
        let mut client = worker("sleep 0.4", "echo 1");
        assert_eq!(run(&mut client).0.unwrap(), 0.);
        assert_eq!(run(&mut client).0.unwrap(), 0.);
        assert!(client.alive());
        drop(client);

        // A worker that answers, but with an output that cannot be used.
        let mut client = worker("trap '' TERM", "echo 1");
        run(&mut client).0.unwrap();
        let started = Instant::now();
        client.kill();
        assert!(started.elapsed() < Duration::from_millis(500));

        for (case, then, error) in [
            // A hang in a native call: SIGTERM does nothing.
            ("hang", "trap '' TERM; exec sleep 30", "timed out"),
            ("late", "sleep 0.5; echo 1", "timed out"),
            ("partial", "printf 1; exec sleep 30", "timed out"),
            ("death", "exit 3", "exited"),
        ] {
            let mut client = worker(":", then);
            run(&mut client).0.unwrap();
            let (result, took) = run(&mut client);
            eprintln!("eGPU worker {case}: {:.0} ms", took.as_secs_f64() * 1e3);
            assert!(result.unwrap_err().to_string().contains(error), "{case}");
            assert!(took < Duration::from_millis(900), "{case}: {took:?}");
            assert!(!client.alive(), "{case}");
            // Dropping it must not wait again.
            let started = Instant::now();
            drop(client);
            assert!(started.elapsed() < Duration::from_millis(500), "{case}");
        }
        assert_eq!(RETIRING.load(Ordering::Acquire), 0);

        // The kernel does not let the killed worker go.
        let mut client = worker(":", "exec sleep 30");
        run(&mut client).0.unwrap();
        client.failed = true;
        let started = Instant::now();
        client.stop_when(|_| false);
        let took = started.elapsed();
        eprintln!("eGPU worker stuck: {:.0} ms", took.as_secs_f64() * 1e3);
        assert!(took >= KILL_WAIT && took < Duration::from_millis(900));
        drop(client);
        let started = Instant::now();
        while RETIRING.load(Ordering::Acquire) > 0 {
            assert!(started.elapsed() < Duration::from_secs(5), "never reaped");
            thread::sleep(Duration::from_millis(5));
        }

        // Nobody else opens the eGPU until it is gone.
        RETIRING.fetch_add(1, Ordering::AcqRel);
        let refused = Client::load_command(Command::new("true"), Path::new("model"), CAMERA);
        RETIRING.fetch_sub(1, Ordering::AcqRel);
        let error = refused.err().expect("refused").to_string();
        assert!(crate::model_delivery::failure::gpu_worker_busy(&error));
    }
}
