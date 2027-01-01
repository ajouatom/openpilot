//! The first eGPU load of a drive against the real protocol: a stand-in for
//! precompiled_worker.py answers, everything on this side is the product.
use openpilot_driving_modeld::{
    recovery::Recovery, recovery_policy::State, recovery_prepare::Preparation,
};
use openpilot_usbgpu::worker::{Info, Metadata};
use std::{
    fs,
    path::PathBuf,
    thread,
    time::{Duration, Instant},
};

const CAMERA: [u32; 2] = [1344, 760];
const N16: &str = "52205044e136efb64a6a841c9b016cf35b1db81186dd0f941b62eee5ebdcde24";
const WORKER: &str = r#"
import json,os,signal,sys,time,pathlib
d=pathlib.Path(sys.argv[1]).parent
f=lambda n,v: (d/n).read_text() if (d/n).exists() else v
if (d/'fail_once').exists():
  text=(d/'fail_once').read_text(); (d/'fail_once').unlink()
  print('ERROR '+json.dumps(text),flush=True); sys.exit(1)
(d/'args').write_text(' '.join(sys.argv[5:]))
time.sleep(float(f('load_s','0')))
signal.signal(signal.SIGTERM,lambda *_:(time.sleep(float(f('exit_s','0'))),os._exit(0)))
info=json.loads((d/'info.json').read_text())
open(sys.argv[2],'r+b').truncate(info['size'])
o=sys.stdout.buffer; o.write(json.dumps(info).encode()+b'\n'); o.flush()
n=0
while c:=sys.stdin.buffer.read(1):
  if c==b'z': o.write(b'Z\n')
  elif c==b'r': n+=1; time.sleep(float(f('frame_s','0'))); o.write(b'0\n' if f('held','')==str(n) else b'1\n')
  else: break
  o.flush()
"#;

struct Rig {
    root: tempfile::TempDir,
    model: PathBuf,
}
impl Rig {
    /// An installed model with no native package, as Springbock is.
    fn new(files: &[(&str, &str)]) -> Self {
        let root = tempfile::tempdir().unwrap();
        let script = root
            .path()
            .join("op/openpilot/selfdrive/modeld/precompiled_worker.py");
        fs::create_dir_all(script.parent().unwrap()).unwrap();
        fs::create_dir_all(root.path().join("op/rust/bin")).unwrap();
        fs::write(&script, WORKER).unwrap();
        let directory = root.path().join("precompiled").join(N16);
        fs::create_dir_all(directory.join("runtime-0123456789abcdef")).unwrap();
        fs::write(
            directory.join("installed.json"),
            r#"{"format":"comma-generic-onnx","runtime":{"sha256":"0123456789abcdef"},
                "pickle":{"sha256":"52205044e136efb64a6a841c9b016cf35b1db81186dd0f941b62eee5ebdcde24"},
                "runtime_directory":"runtime-0123456789abcdef"}"#,
        )
        .unwrap();
        let model = directory.join("model.pkl");
        fs::File::create(&model)
            .unwrap()
            .set_len(822_465_506)
            .unwrap();
        let metadata: Metadata = serde_json::from_slice(
            &fs::read(
                PathBuf::from(env!("CARGO_MANIFEST_DIR"))
                    .join("../../../device-inputs/usbgpu-models")
                    .join(N16)
                    .join("model.hcq-meta.json"),
            )
            .unwrap(),
        )
        .unwrap();
        let device = root.path().join("usb/2-1");
        fs::create_dir_all(&device).unwrap();
        for (name, value) in [
            ("idVendor", "add1"),
            ("idProduct", "0001"),
            ("speed", "10000"),
            ("devnum", "7\n"),
        ] {
            fs::write(device.join(name), value).unwrap();
        }
        let info = Info::new(metadata, CAMERA).unwrap();
        fs::write(
            directory.join("info.json"),
            serde_json::to_vec(&info).unwrap(),
        )
        .unwrap();
        for (name, value) in files {
            fs::write(directory.join(name), value).unwrap();
        }
        Self { root, model }
    }
    fn recovery(&self) -> Recovery {
        let bin = self.root.path().join("op/rust/bin");
        let preparation = Preparation::capture(
            &self.model,
            &bin.join("openpilot-usbgpu-worker"),
            &bin.join("usbgpu-assets"),
            &self.root.path().join("usb"),
            CAMERA,
        )
        .unwrap();
        let mut recovery = Recovery::at(
            preparation,
            &self.root.path().join("status.json"),
            &self.root.path().join("budget.json"),
        )
        .unwrap();
        recovery.policy.startup();
        recovery
    }
}
#[derive(Clone, Copy)]
struct Frame {
    work: f64,
    present: bool,
    controlling: bool,
}
const GOOD: Frame = Frame {
    work: 0.02,
    present: true,
    controlling: false,
};
/// A 20 Hz frame thread until handover, `Stopped` or `limit`.
fn drive(recovery: &mut Recovery, limit: f64, frame: impl Fn(f64) -> Frame) -> bool {
    let started = Instant::now();
    while started.elapsed().as_secs_f64() < limit {
        let t = started.elapsed().as_secs_f64();
        let Frame {
            work,
            present,
            controlling,
        } = frame(t);
        recovery
            .observe(1000. + t, true, work, false, controlling)
            .unwrap();
        if recovery.tick(1000. + t, present, true).unwrap().is_some() {
            return true;
        }
        if recovery.policy.state == State::Stopped {
            return false;
        }
        thread::sleep(Duration::from_millis(45));
    }
    false
}

#[test]
fn a_first_load_is_used_like_on_carrot_wip() {
    // C3X on the AMD warp takes 51 ms a frame, a small core more: carrot uses it.
    let rig = Rig::new(&[("frame_s", "0.08")]);
    // The file for the screen cannot be written: no reason to do without it.
    fs::create_dir(rig.root.path().join("status.json")).unwrap();
    let mut recovery = rig.recovery();
    assert!(
        drive(&mut recovery, 20., |_| GOOD),
        "stopped: {}",
        recovery.detail
    );
    // Without --recovery the worker may use the C3X's own GPU for the images.
    let arguments = fs::read_to_string(rig.model.with_file_name("args")).unwrap();
    assert_eq!(arguments, "");
}

#[test]
fn a_unit_slower_than_the_drive_allows_does_not_pass_its_test() {
    let rig = Rig::new(&[("frame_s", "0.2")]);
    let mut recovery = rig.recovery();
    assert!(!drive(&mut recovery, 6., |_| GOOD));
    let detail = "test calculation 2: precompiled eGPU worker timed out";
    assert_eq!(recovery.detail, detail);
    // Its next load may be faster: a delay, and no mark on the model file.
    assert_eq!(recovery.policy.state, State::Waiting);
    assert!(rig.model.with_file_name("last_failure.json").exists());
    assert!(!rig.model.with_file_name("rejected").exists());
}

#[test]
fn one_withheld_test_output_is_no_fault_of_the_model() {
    let rig = Rig::new(&[("held", "3")]);
    let mut recovery = rig.recovery();
    let used = drive(&mut recovery, 20., |_| GOOD);
    assert!(used, "stopped: {}", recovery.detail);
    assert!(!rig.model.with_file_name("rejected").exists());
}

#[test]
fn slow_internal_frames_and_a_short_usb_gap_do_not_end_a_first_load() {
    let rig = Rig::new(&[("load_s", "2")]);
    let mut recovery = rig.recovery();
    let used = drive(&mut recovery, 20., |t| Frame {
        work: 0.09,
        present: !(4. ..5.2).contains(&t),
        ..GOOD
    });
    assert!(used, "stopped: {}", recovery.detail);
    assert_eq!(recovery.policy.budget.attempts, 0, "one load was enough");
}

#[test]
fn gpu_power_that_comes_up_late_gets_another_load() {
    let rig = Rig::new(&[(
        "fail_once",
        "Traceback\nRuntimeError: PCIe link not up (LTSSM=0x00)\n",
    )]);
    let mut recovery = rig.recovery();
    assert!(!drive(&mut recovery, 5., |_| GOOD));
    // What the user and the log get while it waits: the step and the reason.
    let line = "GPU load: RuntimeError: PCIe link not up (LTSSM=0x00)";
    assert_eq!(recovery.detail, line);
    let status = fs::read(rig.root.path().join("status.json")).unwrap();
    let status: serde_json::Value = serde_json::from_slice(&status).unwrap();
    assert_eq!(
        (&status["state"], &status["detail"]),
        (&"waiting".into(), &line.into())
    );
    // The second load is still the first use: no 2 GiB of free memory needed.
    recovery.policy.next_attempt = 0.;
    assert!(
        drive(&mut recovery, 20., |_| GOOD),
        "stopped: {}",
        recovery.detail
    );
}

#[test]
fn a_late_frame_while_controlling_cancels_the_load_and_says_so() {
    let rig = Rig::new(&[("load_s", "3")]);
    let mut recovery = rig.recovery();
    drive(&mut recovery, 5.5, |t| Frame {
        work: if t > 4.5 { 0.09 } else { 0.02 },
        controlling: true,
        ..GOOD
    });
    assert_eq!(recovery.policy.state, State::Waiting);
    assert_eq!(
        recovery.detail,
        "GPU load: internal model publication delayed"
    );
    assert_eq!(recovery.policy.budget.bad_loads, 1);
}

/// 20 Hz frames in accelerated time until handover (true) or this state.
fn until(recovery: &mut Recovery, now: &mut f64, may_join: bool, state: State) -> bool {
    for _ in 0..1000 {
        *now += 0.05;
        recovery.observe(*now, true, 0.02, false, false).unwrap();
        if recovery.tick(*now, true, may_join).unwrap().is_some() {
            return true;
        }
        if recovery.policy.state == state {
            return false;
        }
        thread::sleep(Duration::from_millis(10));
    }
    panic!("{:?}: {}", recovery.policy.state, recovery.detail);
}

#[test]
fn a_worker_loaded_before_the_egpu_was_away_does_not_take_over() {
    let rig = Rig::new(&[("exit_s", "0.3")]);
    let mut recovery = rig.recovery();
    // An earlier ignition of this boot ended its recoveries.
    recovery.policy.budget.stopped = true;
    let mut now = 1000.;
    assert!(!until(&mut recovery, &mut now, false, State::Ready));
    // Five minutes on the motorway: loaded, and no moment to hand over.
    now += 300.;
    assert!(!until(&mut recovery, &mut now, false, State::Ready));
    // Out and in again between two looks at the USB list, once a second, so
    // that `present` never changes.
    fs::write(rig.root.path().join("usb/2-1/devnum"), "8\n").unwrap();
    assert!(!until(&mut recovery, &mut now, false, State::Waiting));
    assert!(recovery.detail.contains("unplugged"), "{}", recovery.detail);
    // The eGPU that is there now is loaded and used, 10 s later.
    now += 10.;
    assert!(until(&mut recovery, &mut now, true, State::Stopped));
}
