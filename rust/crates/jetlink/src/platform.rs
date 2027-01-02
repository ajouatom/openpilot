//! Small Linux scheduler/signal boundary. No hardware ownership lives here.
use std::{
    io::{self, Write},
    marker::PhantomData,
    rc::Rc,
    sync::atomic::{AtomicBool, Ordering},
};
pub struct SignalMask(libc::sigset_t, PhantomData<Rc<()>>);
impl SignalMask {
    pub fn block_all() -> io::Result<Self> {
        // SAFETY: FFI layout and initialization: Linux sigset_t is an integer bitset;
        // both writable values are owned on this stack and borrowed only for each call.
        let mut set: libc::sigset_t = unsafe { std::mem::zeroed() };
        // SAFETY: same sigset_t bitset invariant; pthread_sigmask initializes old on success.
        let mut old: libc::sigset_t = unsafe { std::mem::zeroed() };
        // SAFETY: sigfillset receives a valid exclusive sigset_t pointer for the duration of the call.
        if unsafe { libc::sigfillset(&mut set) } != 0 {
            return Err(io::Error::last_os_error());
        }
        // SAFETY: initialized set and exclusive old are distinct valid stack allocations.
        let result = unsafe { libc::pthread_sigmask(libc::SIG_BLOCK, &set, &mut old) };
        if result != 0 {
            return Err(io::Error::from_raw_os_error(result));
        }
        Ok(Self(old, PhantomData))
    }
}
impl Drop for SignalMask {
    fn drop(&mut self) {
        // SAFETY: self.0 was returned by pthread_sigmask and remains initialized;
        // the optional oldset is null because no returned mask is requested.
        let result =
            unsafe { libc::pthread_sigmask(libc::SIG_SETMASK, &self.0, std::ptr::null_mut()) };
        if result != 0 {
            eprintln!(
                "jetlink signal-mask restore: {}",
                io::Error::from_raw_os_error(result)
            );
        }
    }
}
fn set_scheduler(policy: libc::c_int, parameter: &libc::sched_param) -> io::Result<()> {
    // SAFETY: initialized parameter is borrowed during this call; pid 0 selects this thread.
    if unsafe { libc::sched_setscheduler(0, policy, parameter) } != 0 {
        return Err(io::Error::last_os_error());
    }
    Ok(())
}
fn sched_param(priority: i32) -> libc::sched_param {
    // SAFETY: zero initializes all integer/time fields on Linux GNU and musl.
    let mut parameter: libc::sched_param = unsafe { std::mem::zeroed() };
    parameter.sched_priority = priority;
    parameter
}
pub fn scheduler(priority: Option<i32>) -> io::Result<()> {
    let policy = if priority.is_some() {
        libc::SCHED_FIFO
    } else {
        libc::SCHED_OTHER
    };
    set_scheduler(policy, &sched_param(priority.unwrap_or(0)))
}

fn is_realtime_policy(policy: libc::c_int) -> bool {
    let base_policy = policy & !libc::SCHED_RESET_ON_FORK;
    !matches!(
        base_policy,
        libc::SCHED_OTHER | libc::SCHED_BATCH | libc::SCHED_IDLE
    )
}

/// The RPC worker needs realtime wakeups, but its CPU warps must yield to
/// control daemons. Restore on the same thread, including during unwinding.
#[must_use]
pub(crate) struct WarpPriorityGuard {
    saved: Option<(libc::c_int, libc::sched_param)>,
    _thread: PhantomData<Rc<()>>,
}

fn current_policy() -> io::Result<libc::c_int> {
    // SAFETY: pid 0 queries only the calling thread.
    let policy = unsafe { libc::sched_getscheduler(0) };
    if policy < 0 {
        return Err(io::Error::last_os_error());
    }
    Ok(policy)
}

pub(crate) fn lower_for_warp() -> io::Result<WarpPriorityGuard> {
    let policy = current_policy()?;
    if !is_realtime_policy(policy) {
        return Ok(WarpPriorityGuard {
            saved: None,
            _thread: PhantomData,
        });
    }
    lower_from(policy, set_scheduler)
}

fn lower_from(
    policy: libc::c_int,
    set: impl FnOnce(libc::c_int, &libc::sched_param) -> io::Result<()>,
) -> io::Result<WarpPriorityGuard> {
    let mut parameter = sched_param(0);
    // SAFETY: pid 0 selects this thread and the output is exclusively borrowed.
    if unsafe { libc::sched_getparam(0, &mut parameter) } != 0 {
        return Err(io::Error::last_os_error());
    }
    // Linux requires CAP_SYS_NICE to clear RTKit's RESET_ON_FORK flag.
    // Preserve the flag even when switching to normal scheduling.
    set(
        libc::SCHED_OTHER | (policy & libc::SCHED_RESET_ON_FORK),
        &sched_param(0),
    )?;
    Ok(WarpPriorityGuard {
        saved: Some((policy, parameter)),
        _thread: PhantomData,
    })
}

impl Drop for WarpPriorityGuard {
    fn drop(&mut self) {
        let Some((policy, parameter)) = &self.saved else {
            return;
        };
        if let Err(error) = set_scheduler(*policy, parameter) {
            static WARNED: AtomicBool = AtomicBool::new(false);
            if !WARNED.swap(true, Ordering::Relaxed) {
                let _ = writeln!(io::stderr(), "jetlink RPC scheduler restore: {error}");
            }
        }
    }
}

pub fn background() {
    if let Err(error) = scheduler(None) {
        eprintln!("jetlink background scheduler: {error}");
    }
    if let Err(error) = widen_affinity() {
        eprintln!("jetlink worker affinity: {error}");
    }
}
/// carrot's daemon.py `update_affinity`: while onroad the daemon's serving
/// thread is realtime at the lowest priority, so a request from modeld or a
/// reply from the peer is not left waiting behind ordinary processes; offroad
/// it is an ordinary thread again. carrot also confines the daemon to cores
/// 0-3 at the same point; that part is not applied here (see the hand-off).
#[derive(Default)]
pub struct OnroadScheduling {
    applied: Option<bool>,
    checked: Option<std::time::Instant>,
}
impl OnroadScheduling {
    /// Re-evaluated at most once a second; `onroad` is only called then.
    pub fn update(&mut self, onroad: impl FnOnce() -> bool) {
        let now = std::time::Instant::now();
        if self
            .checked
            .is_some_and(|checked| now.duration_since(checked).as_secs() < 1)
        {
            return;
        }
        self.checked = Some(now);
        if !std::path::Path::new("/TICI").is_file() {
            return;
        }
        let onroad = onroad()
            && std::fs::read_to_string("/sys/devices/system/cpu/cpu7/online")
                .is_ok_and(|online| online.trim() == "1");
        if self.applied == Some(onroad) {
            return;
        }
        match scheduler(onroad.then_some(1)) {
            Ok(()) => self.applied = Some(onroad),
            Err(error) => eprintln!("jetlink daemon scheduling: {error}"),
        }
    }
}

/// modeld's priority (`config_realtime_process(7, 54)`).
const FRAME_PRIORITY: i32 = 54;

/// Scheduling for the thread that carries one frame to the daemon and back.
/// carrot's modeld does this exchange on its own realtime thread; here a
/// separate thread does it while the frame thread waits, so it gets the same
/// priority. As a normal-priority thread it was woken up to 20 ms late on a
/// busy device (drive 2026-11-11: 6 of 20 slow frames).
/// Return whether it is safe to run CPU camera work on this thread.
pub fn frame_worker() -> bool {
    let widened = match widen_affinity() {
        Ok(()) => true,
        Err(error) => {
            eprintln!("jetlink worker affinity: {error}");
            false
        }
    };
    // Only the device grants realtime scheduling; elsewhere keep the default.
    if std::path::Path::new("/TICI").is_file() {
        if let Err(error) = scheduler(Some(FRAME_PRIORITY)) {
            eprintln!("jetlink worker priority: {error}");
        }
    }
    widened
}
fn widen_affinity() -> io::Result<()> {
    let inherited = rustix::thread::sched_getaffinity(None)?;
    let mut all = rustix::thread::CpuSet::new();
    let count = inherited.count();
    for entry in std::fs::read_dir("/sys/devices/system/cpu")? {
        let entry = entry?;
        let name = entry.file_name();
        let name = name.to_string_lossy();
        if let Some(cpu) = name
            .strip_prefix("cpu")
            .and_then(|v| v.parse::<usize>().ok())
            .filter(|cpu| *cpu < rustix::thread::CpuSet::MAX_CPU)
        {
            if count != 1 || !inherited.is_set(cpu) {
                all.set(cpu);
            }
        }
    }
    if all.count() == 0 {
        return Err(io::Error::other("no other CPU available"));
    }
    rustix::thread::sched_setaffinity(None, &all)?;
    Ok(())
}
#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_background_policies_skip_demotion_even_with_reset_on_fork() {
        for flags in [0, libc::SCHED_RESET_ON_FORK] {
            for base in [libc::SCHED_FIFO, libc::SCHED_RR, libc::SCHED_DEADLINE] {
                assert!(is_realtime_policy(base | flags));
            }
            for base in [libc::SCHED_OTHER, libc::SCHED_BATCH, libc::SCHED_IDLE] {
                assert!(!is_realtime_policy(base | flags));
            }
        }
    }

    #[test]
    fn ordinary_worker_keeps_its_policy_without_a_restore() {
        std::thread::spawn(|| {
            scheduler(None).unwrap();
            let guard = lower_for_warp().unwrap();
            assert!(guard.saved.is_none());
            assert_eq!(current_policy().unwrap(), libc::SCHED_OTHER);
            drop(guard);
            assert_eq!(current_policy().unwrap(), libc::SCHED_OTHER);
        })
        .join()
        .unwrap();
    }

    #[test]
    fn refused_demotion_returns_the_error_before_warp() {
        for flags in [0, libc::SCHED_RESET_ON_FORK] {
            let result = lower_from(libc::SCHED_FIFO | flags, |policy, param| {
                assert_eq!(policy, libc::SCHED_OTHER | flags);
                assert_eq!(param.sched_priority, 0);
                Err(io::Error::from_raw_os_error(libc::EPERM))
            });
            assert_eq!(result.err().unwrap().raw_os_error(), Some(libc::EPERM));
        }
    }

    #[test]
    fn scoped_wide_inherits_normal_policy_and_drop_restores_the_worker() {
        std::thread::spawn(|| {
            // Exercise the real Linux save/set/restore calls without requiring
            // CAP_SYS_NICE. Force the demotion path from a reversible policy.
            let original = libc::SCHED_BATCH | libc::SCHED_RESET_ON_FORK;
            set_scheduler(original, &sched_param(0)).unwrap();
            let enter = || lower_from(original, set_scheduler).unwrap();
            {
                let _guard = enter();
                assert_eq!(
                    current_policy().unwrap(),
                    libc::SCHED_OTHER | libc::SCHED_RESET_ON_FORK
                );
                std::thread::scope(|scope| {
                    let wide = scope.spawn(|| current_policy().unwrap());
                    assert_eq!(wide.join().unwrap(), libc::SCHED_OTHER);
                });
            }
            assert_eq!(current_policy().unwrap(), original);
            let failed_warp = || -> io::Result<()> {
                let _guard = enter();
                Err(io::Error::other("warp failed"))
            };
            assert!(failed_warp().is_err());
            assert_eq!(current_policy().unwrap(), original);
            assert!(std::panic::catch_unwind(|| {
                let _guard = enter();
                panic!("warp panicked");
            })
            .is_err());
            assert_eq!(current_policy().unwrap(), original);
        })
        .join()
        .unwrap();
    }

    #[test]
    fn signal_mask_restores_and_background_scheduler_runs_on_its_thread() {
        // Given a dedicated native thread, when masking and restoring signals and
        // selecting SCHED_OTHER, then every real syscall succeeds without altering the test runner.
        std::thread::spawn(|| {
            let mask = super::SignalMask::block_all().unwrap();
            drop(mask);
            super::scheduler(None).unwrap();
        })
        .join()
        .unwrap();
    }
}
