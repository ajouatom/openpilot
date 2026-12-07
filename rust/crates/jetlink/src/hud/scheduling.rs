//! carrot's `common/display_scheduling.DisplayScheduler(7, enabled=True)` for
//! one display worker thread: onroad it runs niced on core 7 next to the camera
//! and model work it must not delay; offroad on the little cores.
use std::time::{Duration, Instant};

const LITTLE_CORES: [usize; 4] = [0, 1, 2, 3];
const ONROAD_CORE: usize = 7;
const DISPLAY_NICE: i32 = 19;

pub(super) struct DisplayScheduler {
    onroad: Option<bool>,
    next_check: Option<Instant>,
    params: Option<openpilot_params::Params>,
}
impl DisplayScheduler {
    pub(super) fn new() -> Self {
        Self {
            onroad: None,
            next_check: None,
            params: openpilot_params::Params::for_runtime().ok(),
        }
    }
    pub(super) fn onroad(&self) -> bool {
        self.params
            .as_ref()
            .is_some_and(|params| params.get_bool("IsOnroad").unwrap_or(false))
    }
    /// Applied to the calling thread at most every 0.5 s or on a change.
    pub(super) fn update(&mut self) {
        let onroad = self.onroad();
        let now = Instant::now();
        if Some(onroad) == self.onroad && self.next_check.is_some_and(|next| now < next) {
            return;
        }
        self.onroad = Some(onroad);
        self.next_check = Some(now + Duration::from_millis(500));
        if !std::path::Path::new("/TICI").is_file() {
            return;
        }
        let big = onroad && core_online(ONROAD_CORE);
        let _ = crate::platform::scheduler(None);
        let nice = if big { DISPLAY_NICE } else { 0 };
        // Lower priority before moving onto the camera/model core.
        if big {
            set_nice(nice);
        }
        let mut cores = rustix::thread::CpuSet::new();
        if big {
            cores.set(ONROAD_CORE);
        } else {
            LITTLE_CORES.iter().for_each(|core| cores.set(*core));
        }
        if rustix::thread::sched_setaffinity(None, &cores).is_err() {
            // A power-save transition can offline the target after the check.
            let mut little = rustix::thread::CpuSet::new();
            LITTLE_CORES.iter().for_each(|core| little.set(*core));
            let _ = rustix::thread::sched_setaffinity(None, &little);
        }
        if !big {
            // Older service limits may forbid raising nice again; staying low is safe.
            set_nice(nice);
        }
    }
}

fn core_online(core: usize) -> bool {
    std::fs::read_to_string(format!("/sys/devices/system/cpu/cpu{core}/online"))
        .is_ok_and(|value| value.trim() == "1")
}

fn set_nice(nice: i32) {
    let tid = rustix::thread::gettid().as_raw_nonzero().get();
    // SAFETY: setpriority only reads its scalar arguments; PRIO_PROCESS with a
    // Linux thread id changes that one thread.
    unsafe {
        libc::setpriority(libc::PRIO_PROCESS, tid as libc::id_t, nice);
    }
}
