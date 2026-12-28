use rustix::process::{Signal, getppid, set_parent_process_death_signal};
use rustix::thread::{CpuSet, sched_setaffinity};
use std::{env, io};

pub(super) fn prepare() -> io::Result<()> {
    if let Some(parent) = env::var_os("CARROT_WEB_WATCHDOG_PID") {
        // If the watchdog was killed before prctl, the new parent is already visible.
        set_parent_process_death_signal(Some(Signal::KILL))?;
        let expected = parent.to_str().and_then(|value| value.parse().ok());
        if getppid().is_none_or(|pid| Some(pid.as_raw_nonzero()) != expected) {
            return Err(io::Error::other("web watchdog has exited"));
        }
    }
    // Preserve the legacy best-effort affinity. Leave standalone test servers alone.
    if let Ok(cores) = env::var("CARROT_WEB_CORES") {
        let mut set = CpuSet::new();
        for part in cores
            .split(',')
            .map(str::trim)
            .filter(|part| !part.is_empty())
        {
            let Some(core) = part.parse().ok().filter(|&n| n < CpuSet::MAX_CPU) else {
                eprintln!("invalid CARROT_WEB_CORES, keeping inherited CPU affinity");
                return Ok(());
            };
            set.set(core);
        }
        if set.count() > 0
            && let Err(err) = sched_setaffinity(None, &set)
        {
            eprintln!("could not set web CPU affinity: {err}");
        }
    }
    Ok(())
}
