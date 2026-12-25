use std::env;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex, PoisonError};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use model::{Clock, ImpactFeedback};
use serde_json::Value;

use super::feedback::{self, Mailbox, Next};
use super::params::on_device;
use super::signal_light::{self, SignalMemory};
use super::{Params, STATUS_MAX_BYTES, Status, compute, indicator, jetlink, shell};
use crate::inputs::{FileValues, Inputs, SignalLight};
use crate::settings;

/// 신호 색은 카메라 한 장마다 바뀐다. 신호 안내를 켰을 때만 이 간격으로 읽는다.
const SIGNAL_TICK: Duration = Duration::from_millis(50);
/// 나머지는 이만큼 늦어도 눈에 띄지 않는다.
const TICK: Duration = Duration::from_millis(200);
const INDICATOR_EVERY: f64 = 0.2;
const SETTINGS_EVERY: f64 = 0.5;

/// 지금 시각. 단조 시계는 다른 프로그램이 파일에 적는 `time.monotonic()`과 같아야 한다.
#[derive(Clone, Copy, Debug)]
pub struct Now {
    pub monotonic_s: f64,
    pub local: Clock,
}

#[derive(Clone, Debug)]
pub struct FilePaths {
    pub params: Params,
    /// 살아 있는 상태 파일이 놓이는 메모리 폴더
    pub memory: PathBuf,
    /// 재부팅하면 사라지는 설정 저장소
    pub memory_params: Params,
    /// eGPU 모델을 받아 두는 폴더
    pub models: PathBuf,
    /// B1/S3 장치를 등록했으면 있는 파일
    pub enrolled_bridge: PathBuf,
}

impl FilePaths {
    /// openpilot 이 쓰는 자리. `modeld/big_model.py` `model_cache_dir`
    pub fn open() -> Self {
        let models = match env::var_os("CARROT_BIG_MODEL_DIR") {
            Some(dir) => PathBuf::from(dir),
            None if on_device() => PathBuf::from("/data/media/0/carrot/models"),
            None => PathBuf::from(env::var_os("HOME").unwrap_or_default()).join(".comma/models"),
        };
        Self {
            params: Params::open(),
            memory: PathBuf::from("/dev/shm"),
            memory_params: Params::within(Path::new("/dev/shm/params")),
            models,
            enrolled_bridge: PathBuf::from("/data/carrot/b1-monitor.json"),
        }
    }
}

/// 파일을 읽는 스레드. 화면 스레드는 바뀐 값만 받아 간다.
pub struct FileReader {
    shared: Arc<Shared>,
    taken: u64,
    thread: Option<JoinHandle<()>>,
}

#[derive(Default)]
struct Shared {
    latest: Mutex<FileValues>,
    version: AtomicU64,
    mailbox: Mailbox,
}

impl FileReader {
    pub fn spawn(paths: FilePaths, now: fn() -> Now) -> std::io::Result<Self> {
        let shared = Arc::new(Shared::default());
        let writer = Arc::clone(&shared);
        let thread = thread::Builder::new().name("onroad-files".into()).spawn(move || {
            let mut sweep = Sweep::new(paths, now);
            let mut due = Instant::now();
            loop {
                match writer.mailbox.next(due) {
                    // 답을 못 쓰면 안내를 띄운 쪽이 재부팅을 그만둔다.
                    Next::Write(reply) => drop(feedback::write(&sweep.paths.memory_params, &reply)),
                    Next::Closed => break,
                    Next::Due => {
                        if sweep.run() {
                            writer.publish(&sweep.values);
                        }
                        due = Instant::now() + sweep.rest();
                    }
                }
            }
        })?;
        Ok(Self { shared, taken: 0, thread: Some(thread) })
    }

    /// 바뀐 것이 있으면 옮긴다. 쓰는 중이면 기다리지 않고 다음 프레임에 받는다.
    pub fn poll(&mut self, inputs: &mut Inputs) {
        let version = self.shared.version.load(Ordering::Acquire);
        if version == self.taken {
            return;
        }
        if let Ok(latest) = self.shared.latest.try_lock() {
            inputs.files.clone_from(&latest);
            self.taken = version;
        }
    }

    /// 충격 안내에 답한다. 파일은 이 스레드가 곧바로 쓰고, 부른 쪽은 기다리지 않는다.
    pub fn reply(&self, feedback: ImpactFeedback) {
        self.shared.mailbox.post(feedback);
    }
}

impl Shared {
    fn publish(&self, values: &FileValues) {
        self.latest.lock().unwrap_or_else(PoisonError::into_inner).clone_from(values);
        self.version.fetch_add(1, Ordering::Release);
    }
}

impl Drop for FileReader {
    fn drop(&mut self) {
        self.shared.mailbox.close();
        if let Some(thread) = self.thread.take() {
            // 스레드가 죽었어도 화면은 마지막 값으로 끝까지 간다.
            let _ = thread.join();
        }
    }
}

/// 다른 프로그램이 적는 상태 파일들.
struct Records {
    indicator: Status,
    signal: Status,
    impact: Status,
    bridge: Status,
    jetlink: Status,
    jetlink_model: Status,
    recovery: Status,
    delivery: Status,
}

impl Records {
    fn new(paths: &FilePaths) -> Self {
        let memory = |name: &str, max_bytes| Status::new(paths.memory.join(name), max_bytes);
        Self {
            indicator: memory("carrot-indicator-display.json", indicator::MAX_BYTES),
            signal: memory("carrot_signal_display.json", signal_light::MAX_BYTES),
            impact: Status::new(paths.memory_params.path("ImpactDashcamNotice"), STATUS_MAX_BYTES),
            bridge: memory("carrot-b1-link.json", shell::BRIDGE_MAX_BYTES),
            jetlink: memory("carrot-jetlink.json", STATUS_MAX_BYTES),
            jetlink_model: memory("carrot-jetlink-model.json", STATUS_MAX_BYTES),
            recovery: memory("carrot-egpu-recovery.json", STATUS_MAX_BYTES),
            delivery: Status::new(paths.models.join("status.json"), STATUS_MAX_BYTES),
        }
    }
}

/// 저마다의 간격으로 파일을 읽는다.
struct Sweep {
    records: Records,
    paths: FilePaths,
    /// 파일에 적힌 시각과 견줄 때는 반드시 그 파일을 읽은 뒤에 부른다. 먼저 재 두면 그사이에 새로 쓰인
    /// 파일이 앞날의 것으로 보여 버려진다.
    now: fn() -> Now,
    values: FileValues,
    signal: SignalMemory,
    indicator_due: f64,
    settings_due: f64,
}

impl Sweep {
    fn new(paths: FilePaths, now: fn() -> Now) -> Self {
        Self {
            records: Records::new(&paths),
            paths,
            now,
            values: FileValues::default(),
            signal: SignalMemory::default(),
            indicator_due: 0.0,
            settings_due: 0.0,
        }
    }

    /// 다음에 읽을 때까지 쉬는 시간.
    fn rest(&self) -> Duration {
        if self.values.signal_light.wanted { SIGNAL_TICK } else { TICK }
    }

    /// 화면에 알릴 값이 바뀌었으면 참. 첫 번째는 늘 알린다.
    fn run(&mut self) -> bool {
        let first = self.settings_due == 0.0;
        let before = self.values.clone();
        let Now { monotonic_s: at, local } = (self.now)();
        self.values.clock = local;
        if at >= self.settings_due {
            self.settings_due = at + SETTINGS_EVERY;
            self.read_settings();
        }
        if at >= self.indicator_due {
            self.indicator_due = at + INDICATOR_EVERY;
            self.records.indicator.read();
        }
        self.values.impact = shell::impact(&mut self.records.impact, &self.paths.params);
        self.read_lights();
        first || self.values != before
    }

    fn read_settings(&mut self) {
        let (params, records, now) = (&self.paths.params, &mut self.records, self.now);
        let seconds = || now().monotonic_s;
        self.values.settings = settings::read(params);
        self.values.always_on_monitor = params.flag("AlwaysOnDM");
        self.values.record_audio = params.flag("RecordAudio");
        self.values.hide_road = shell::hide_road(params);
        self.values.cluster_connected = shell::cluster_connected(params);
        self.values.bridge = shell::bridge(&self.paths.enrolled_bridge, &mut records.bridge, seconds);
        self.values.saved_max_lateral_accel = settings::saved_max_lateral_accel(params);
        self.values.signal_light.wanted = settings::signal_assist(params);
        let link = records.jetlink.read().unwrap_or(&Value::Null);
        let model = records.jetlink_model.read().unwrap_or(&Value::Null);
        let jetlink = jetlink::status(link, model, seconds());
        let recovery = records.recovery.read().and_then(|record| compute::recovery(record, seconds()));
        let delivery = records.delivery.read().and_then(compute::delivery);
        self.values.compute = compute::choose(compute::EgpuFlags::read(params), delivery, jetlink, recovery);
    }

    /// 깜빡이 안내와 신호 색. 시각은 시간대까지 셈해 싸지 않으므로 둘 다 읽은 뒤 한 번만 묻는다.
    fn read_lights(&mut self) {
        let wanted = self.values.signal_light.wanted;
        let signal = if wanted { self.records.signal.read() } else { None };
        let indicator = self.records.indicator.last();
        let seconds = if wanted || indicator.is_some() { (self.now)().monotonic_s } else { 0.0 };
        // 파일이 그대로여도 유효 시간이 지나면 바로 지운다.
        self.values.indicator = indicator.and_then(|record| indicator::parse(record, seconds));
        if wanted {
            self.values.signal_light = self.signal.update(signal, seconds);
        } else {
            self.signal = SignalMemory::default();
            self.values.signal_light = SignalLight::default();
        }
    }
}

#[cfg(test)]
mod tests {
    use capnp::message::Builder;
    use capnp::serialize::write_message_to_words;
    use model::{AssistColor, BridgeLink, ComputeState, ImpactReply, ImpactToken};

    use super::super::testing::Folder;
    use super::*;
    use crate::car_capnp::car_params;

    const NOW: Now =
        Now { monotonic_s: 50.0, local: Clock { hour: 9, minute: 5, month: 1, day: 2, weekday: 3 } };

    #[test]
    fn missing_files_mean_defaults() {
        let folder = Folder::new("empty");
        let mut sweep = Sweep::new(folder.paths(), || NOW);
        assert!(sweep.run());
        assert_eq!((sweep.values.settings.show_tpms, sweep.values.settings.show_debug_ui), (1, false));
        assert_eq!((&sweep.values.compute, &sweep.values.indicator), (&None, &None));
        assert!(sweep.values.settings.metric);
        assert!(!sweep.run(), "바뀐 것이 없으면 알리지 않는다");
    }

    #[test]
    fn settings_and_the_saved_car_are_read() {
        let folder = Folder::new("params");
        let mut car = Builder::new_default();
        car.init_root::<car_params::Builder>().set_max_lateral_accel(2.5);
        folder.write("CarParamsPersistent", write_message_to_words(&car));
        for (key, value) in
            [("ShowRadarInfo", "3"), ("ShareData", "1"), ("AlwaysOnDM", "1"), ("IsMetric", "0")]
        {
            folder.write(key, value);
        }
        for (key, value) in [("ObdBleAddress", "x"), ("UsbGpuPresent", "1"), ("UsbGpuLoading", "1")] {
            folder.write(key, value);
        }
        let mut sweep = Sweep::new(folder.paths(), || NOW);
        sweep.run();
        let values = &sweep.values;
        assert_eq!((values.settings.show_radar_info, values.saved_max_lateral_accel), (3, Some(2.5)));
        assert!(!values.settings.metric);
        assert!(values.settings.share_data && values.settings.obd_paired && values.always_on_monitor);
        assert_eq!(values.compute.as_ref().unwrap().state, ComputeState::Loading);
    }

    #[test]
    fn only_the_signal_guide_needs_every_camera_frame() {
        let folder = Folder::new("rest");
        let mut sweep = Sweep::new(folder.paths(), || NOW);
        sweep.run();
        assert_eq!(sweep.rest(), TICK);
        folder.write("SignalAssistMode", "1");
        let mut sweep = Sweep::new(folder.paths(), || NOW);
        sweep.run();
        assert_eq!(sweep.rest(), SIGNAL_TICK);
    }

    /// 한 바퀴를 시작한 뒤에 쓰인 파일도 방금 쓰인 것이다.
    #[test]
    fn a_file_written_during_the_sweep_is_fresh() {
        static TICKS: AtomicU64 = AtomicU64::new(0);
        // 부를 때마다 1밀리초씩 간다. 파일의 시각은 첫 번째와 두 번째 사이다.
        let now = || Now { monotonic_s: 50.0 + TICKS.fetch_add(1, Ordering::Relaxed) as f64 / 1e3, ..NOW };
        let folder = Folder::new("race");
        folder.write("SignalAssistMode", "1");
        folder.write("b1-monitor.json", "");
        folder.write("carrot-b1-link.json", r#"{"time":50.0005,"state":"ready"}"#);
        folder.write(
            "carrot-jetlink.json",
            r#"{"updated":50.0005,"state":"ready","peer":{"carrot_host":"mac"}}"#,
        );
        folder.write(
            "carrot-indicator-display.json",
            r#"{"version":1,"stamp":50.0005,"state":"request","origin":"turn","direction":"left",
                "reason":"turning","lamp":"off"}"#,
        );
        folder.write(
            "carrot_signal_display.json",
            r#"{"version":1,"stream":"road","session":"a","size":[1344,760],"timestamp":50.0005,"frame_id":1,
                "tracks":[{"id":1,"raw":"red","state":"red","age":0.0,"box":[1,1,2,2]}]}"#,
        );
        let mut sweep = Sweep::new(folder.paths(), now);
        sweep.run();
        let values = &sweep.values;
        assert_eq!(values.compute.as_ref().map(|shown| shown.state), Some(ComputeState::Ready));
        assert_eq!(values.bridge, Some(BridgeLink::Ready));
        assert!(values.indicator.is_some());
        assert_eq!(values.signal_light.color, AssistColor::Red);
    }

    #[test]
    fn the_thread_hands_values_over() {
        let folder = Folder::new("thread");
        folder.write("ShowTpms", "2");
        let mut reader = FileReader::spawn(folder.paths(), || NOW).unwrap();
        let mut inputs = Inputs { recording: true, ..Inputs::default() };
        for _ in 0..100 {
            reader.poll(&mut inputs);
            if inputs.files.settings.show_tpms == 2 {
                break;
            }
            thread::sleep(TICK);
        }
        assert_eq!(inputs.files.settings.show_tpms, 2);
        assert_eq!(inputs.files.clock.hour, 9);
        assert!(inputs.recording, "파일에서 오지 않는 값은 건드리지 않는다");
    }

    #[test]
    fn an_answer_is_written_even_when_the_screen_closes() {
        let folder = Folder::new("answer");
        let paths = FilePaths { memory_params: Params::at(folder.0.join("d")), ..folder.paths() };
        std::fs::create_dir(folder.0.join("d")).unwrap();
        let memory = paths.memory_params.clone();
        let reader = FileReader::spawn(paths, || NOW).unwrap();
        let token = ImpactToken::from("5").unwrap();
        reader.reply(ImpactFeedback { token, reply: ImpactReply::Cancel });
        drop(reader);
        assert_eq!(memory.read("ImpactDashcamFeedback").unwrap(), br#"{"cancel":true,"token":"5"}"#);
    }
}
