//! GPU load from the KGSL busy-cycle counter. sysfs `gpubusy` stands still under the
//! `performance` devfreq governor, which hardware-control always selects.
use rustix::ioctl::{ioctl, opcode, Opcode, Updater};
use std::{
    fs::{File, OpenOptions},
    io,
    path::Path,
};

// KGSL_PERFCOUNTER_GROUP_PWR, register 1: the GMU busy counter that KGSL itself reads for
// DVFS. It ticks at the 19.2 MHz crystal rate, and stays powered when the GPU core
// collapses between frames (IFPC), which the RBBM counters are not restored after.
const GROUP: u32 = 0xc;
const COUNTABLE: u32 = 1;
const HZ: f64 = 19_200_000.;
/// Older samples belong to another drive; their average says nothing about now.
const MAX_AGE: f64 = 5.;

/// `struct kgsl_perfcounter_get`.
#[repr(C)]
#[derive(Default)]
struct Get {
    group: u32,
    countable: u32,
    offset: u32,
    offset_hi: u32,
    padding: u32,
}

/// `struct kgsl_perfcounter_read_group`.
#[repr(C)]
struct Value {
    group: u32,
    countable: u32,
    value: u64,
}

/// `struct kgsl_perfcounter_read`.
#[repr(C)]
struct Read {
    values: *mut Value,
    count: u32,
    padding: [u32; 2],
}

const GET: Opcode = opcode::read_write::<Get>(9, 0x38);
const READ: Opcode = opcode::read_write::<Read>(9, 0x3b);

type Counter = Box<dyn Fn() -> io::Result<u64> + Send>;

pub(crate) struct Gpu {
    counter: Counter,
    previous: Option<(f64, u64)>,
}

impl Gpu {
    /// KGSL holds this counter from GPU start, so GET only adds a reference. It is not
    /// released on close, which is harmless for a counter that is always reserved.
    pub(crate) fn open(path: &Path) -> io::Result<Self> {
        let file = OpenOptions::new().read(true).write(true).open(path)?;
        let mut get = Get {
            group: GROUP,
            countable: COUNTABLE,
            ..Get::default()
        };
        // SAFETY: GET encodes the size of Get, the integer-only struct the kernel copies in and out.
        unsafe { ioctl(&file, Updater::<GET, Get>::new(&mut get)) }?;
        Ok(Self::new(Box::new(move || ticks(&file))))
    }

    pub(crate) fn new(counter: Counter) -> Self {
        Self {
            counter,
            previous: None,
        }
    }

    /// None without a recent earlier sample, or after the counter started over.
    pub(crate) fn percent(&mut self, now: f64) -> Option<f64> {
        let ticks = (self.counter)().ok()?;
        let (then, before) = self.previous.replace((now, ticks))?;
        let busy = ticks.checked_sub(before)? as f64;
        let elapsed = now - then;
        let percent = 100. * busy / (elapsed * HZ);
        // A power-down makes KGSL add its saved total twice: such a jump is not load.
        // Below that, the excess is the time between taking `now` and the read.
        (elapsed > 0. && elapsed < MAX_AGE && percent < 200.).then_some(percent.min(100.))
    }
}

fn ticks(file: &File) -> io::Result<u64> {
    let mut value = Value {
        group: GROUP,
        countable: COUNTABLE,
        value: 0,
    };
    let mut read = Read {
        values: &mut value,
        count: 1,
        padding: [0; 2],
    };
    // SAFETY: READ encodes the size of Read, and `values` points to `count` live entries for the whole call.
    unsafe { ioctl(file, Updater::<READ, Read>::new(&mut read)) }?;
    Ok(value.value)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn fake(samples: Vec<io::Result<u64>>) -> Gpu {
        let samples = std::sync::Mutex::new(samples.into_iter());
        Gpu::new(Box::new(move || samples.lock().unwrap().next().unwrap()))
    }

    #[test]
    fn requests_match_the_kernel_header() {
        assert_eq!((GET, READ), (0xc014_0938, 0xc018_093b));
    }

    #[test]
    fn load_is_busy_ticks_over_elapsed_ticks() {
        // Half a second is 9.6 M ticks.
        let mut gpu = fake(vec![
            Ok(1_000),
            Ok(4_801_000),
            Ok(4_801_000),
            Ok(14_500_000),
        ]);
        assert_eq!(gpu.percent(10.), None);
        assert_eq!(gpu.percent(10.5), Some(50.));
        assert_eq!(gpu.percent(11.), Some(0.));
        assert_eq!(gpu.percent(11.5), Some(100.)); // 101 %: the read came a little late
    }

    #[test]
    fn a_reset_a_jump_and_an_old_sample_give_no_load() {
        let mut gpu = fake(vec![
            Ok(9_000_000),
            Ok(0),
            Ok(1_920_000),
            Ok(1 << 40),
            Ok((1 << 40) + 1_920_000),
            Ok((1 << 40) + 1_920_001),
        ]);
        assert_eq!(gpu.percent(0.), None);
        assert_eq!(gpu.percent(0.5), None);
        assert_eq!(gpu.percent(1.), Some(20.));
        assert_eq!(gpu.percent(1.5), None);
        assert_eq!(gpu.percent(2.), Some(20.));
        assert_eq!(gpu.percent(3_600.), None);
    }

    #[test]
    fn a_failed_read_is_skipped_and_the_next_one_averages_over_it() {
        let mut gpu = fake(vec![
            Ok(0),
            Err(io::ErrorKind::PermissionDenied.into()),
            Ok(9_600_000),
        ]);
        assert_eq!(gpu.percent(0.), None);
        assert_eq!(gpu.percent(0.5), None);
        assert_eq!(gpu.percent(1.), Some(50.));
    }
}
