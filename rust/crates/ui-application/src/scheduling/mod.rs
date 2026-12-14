//! Exact display_scheduling.py sweep/order and verified SCHED_OTHER bootstrap.
use std::{collections::BTreeSet, io};
#[expect(
    unsafe_code,
    reason = "CXX scalar scheduler syscall boundary; no pointers or retained memory"
)]
mod bridge;
mod native;
pub use native::Native;
pub trait Platform {
    fn online(&mut self, core: usize) -> bool;
    fn threads(&mut self, pid: Option<i32>) -> io::Result<Vec<i32>>;
    fn policy(&mut self, tid: i32) -> io::Result<i32>;
    fn set_other(&mut self, tid: i32) -> io::Result<()>;
    fn priority(&mut self, tid: i32) -> io::Result<i32>;
    fn set_priority(&mut self, tid: i32, value: i32) -> io::Result<()>;
    fn affinity(&mut self, tid: i32) -> io::Result<BTreeSet<usize>>;
    fn set_affinity(&mut self, tid: i32, cores: &BTreeSet<usize>) -> io::Result<()>;
}
#[derive(Clone, Copy)]
pub struct Request {
    pub onroad: bool,
    pub force: bool,
    pub child_pid: Option<i32>,
    pub now: f64,
}
pub struct Scheduler {
    pub enabled: bool,
    pub core: usize,
    pub include_little: bool,
    pub extra_onroad_cores: Vec<usize>,
    pub onroad: Option<bool>,
    pub next_check: f64,
}
impl Scheduler {
    pub fn new(enabled: bool) -> Self {
        Self {
            enabled: enabled && cfg!(target_os = "linux"),
            core: 6,
            include_little: false,
            extra_onroad_cores: Vec::new(),
            onroad: None,
            next_check: 0.0,
        }
    }
    pub fn for_ui(enabled: bool, device_type: &str) -> Self {
        let mut value = Self::new(enabled);
        if enabled && matches!(device_type, "tici" | "tizi") {
            value.include_little = true;
            value.extra_onroad_cores.push(7);
        }
        value
    }
    /// joongyu01/carrot-wip-dev d5a465303 (ui.py): the C4 UI runs on core 7
    /// unless an eGPU worker or Jetson HUD children already use it. Core 6
    /// also carries camerad, controlsd and selfdrived there (UI 17 Hz
    /// engaged); core 7 has only modeld and the DM model at real-time
    /// priority, so the nice-19 UI takes just their idle time. A C3/C3X
    /// (`include_little`) is unchanged. The next sweep (0.5 s) applies it.
    pub fn c4_core(&mut self, accelerator: bool) {
        if self.enabled && !self.include_little {
            self.core = if accelerator { 6 } else { 7 };
        }
    }
    pub fn update(&mut self, request: Request, platform: &mut impl Platform) -> io::Result<()> {
        if !self.enabled {
            return Ok(());
        }
        if !request.force && Some(request.onroad) == self.onroad && request.now < self.next_check {
            return Ok(());
        }
        self.onroad = Some(request.onroad);
        self.next_check = request.now + 0.5;
        let big: BTreeSet<_> = std::iter::once(self.core)
            .chain(self.extra_onroad_cores.iter().copied())
            .filter(|core| request.onroad && platform.online(*core))
            .collect();
        let low_priority = !big.is_empty() || (request.onroad && self.include_little);
        let mut cores = if big.is_empty() { little() } else { big };
        if request.onroad && self.include_little {
            cores.extend(little());
        }
        let mut workers = platform.threads(None)?;
        if let Some(pid) = request.child_pid {
            workers.extend(platform.threads(Some(pid))?);
        }
        for tid in workers {
            match worker(
                platform,
                tid,
                Placement {
                    cores: &cores,
                    big: low_priority,
                },
            ) {
                Err(error) if error.raw_os_error() == Some(3) => {}
                result => result?,
            }
        }
        Ok(())
    }
}
fn little() -> BTreeSet<usize> {
    BTreeSet::from([0, 1, 2, 3])
}
struct Placement<'a> {
    cores: &'a BTreeSet<usize>,
    big: bool,
}
fn worker(platform: &mut impl Platform, tid: i32, placement: Placement<'_>) -> io::Result<()> {
    let Placement { cores, big } = placement;
    if platform.policy(tid)? != 0 {
        platform.set_other(tid)?;
    }
    if big && platform.priority(tid)? != 19 {
        platform.set_priority(tid, 19)?;
    }
    if platform.affinity(tid)? != *cores && platform.set_affinity(tid, cores).is_err() {
        platform.set_affinity(tid, &little())?;
    }
    if !big && platform.priority(tid)? != 0 {
        match platform.set_priority(tid, 0) {
            Err(error) if error.kind() == io::ErrorKind::PermissionDenied => {}
            result => result?,
        }
    }
    Ok(())
}
pub fn bootstrap(platform: &mut impl Platform, board: bool) -> io::Result<()> {
    if !board {
        return Ok(());
    }
    platform.set_affinity(0, &BTreeSet::from([0]))?;
    for _ in 0..2 {
        if platform.set_other(0).is_ok() && platform.policy(0).is_ok_and(|policy| policy == 0) {
            return Ok(());
        }
    }
    Err(io::Error::other(
        "UI must run SCHED_OTHER (realtime preemption contract)",
    ))
}

#[cfg(all(test, target_os = "linux"))]
mod c4_core_tests {
    use super::Scheduler;

    /// test_camera_cpu_placement.py: core 7 on mici, core 6 with each
    /// accelerator flag and on a C3.
    #[test]
    fn the_c4_ui_moves_to_core_7_unless_an_accelerator_uses_it() {
        let mut c4 = Scheduler::for_ui(true, "mici");
        assert_eq!(c4.core, 6, "the first sweep, before the loop");
        c4.c4_core(false);
        assert_eq!(c4.core, 7);
        c4.c4_core(true); // eGPU present or active, or a Jetlink badge
        assert_eq!(c4.core, 6);
        for device in ["tici", "tizi"] {
            let mut c3 = Scheduler::for_ui(true, device);
            c3.c4_core(false);
            assert_eq!(c3.core, 6, "{device} is unchanged");
        }
        let mut pc = Scheduler::for_ui(false, "mici");
        pc.c4_core(false);
        assert_eq!(pc.core, 6, "a disabled scheduler is left alone");
    }
}
