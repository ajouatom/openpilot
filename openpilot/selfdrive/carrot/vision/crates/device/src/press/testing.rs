//! 압축 칩의 흉내. 넣은 장면마다 정해진 바이트를 돌려준다.

use std::cell::RefCell;
use std::collections::VecDeque;
use std::fs::File;
use std::io;
use std::os::fd::{AsFd, BorrowedFd};
use std::rc::Rc;

use recorder::{Event, LiveEncoder, LivePlan, Picture};

pub const CONFIG: &[u8] = b"\0\0\0\x01\x67sps\0\0\0\x01\x68pps";
pub const KEY: &[u8] = b"\0\0\0\x01\x65key";
pub const DELTA: &[u8] = b"\0\0\0\x01\x41delta";

/// 시험이 들여다보고 시키는 것.
#[derive(Default)]
pub struct Bench {
    pub opened: Vec<LivePlan>,
    pub closed: usize,
    pub refuse: bool,
    pub bitrates: Vec<u32>,
    /// 넣은 장면을 붙잡고 내놓지 않는다
    pub hold: bool,
    /// 다음에 물으면 오류를 낸다
    pub fail: bool,
    /// 앞의 이만큼은 압축하지 않고 버린다
    pub skip: usize,
}

thread_local! {
    pub static BENCH: Rc<RefCell<Bench>> = Rc::default();
}

pub fn bench<T>(see: impl FnOnce(&mut Bench) -> T) -> T {
    BENCH.with(|bench| see(&mut bench.borrow_mut()))
}

pub fn open(plan: &LivePlan) -> io::Result<Box<dyn LiveEncoder>> {
    bench(|bench| {
        if bench.refuse {
            return Err(io::Error::other("refused"));
        }
        bench.opened.push(*plan);
        Ok(
            Box::new(Fake {
                ready: File::open("/dev/null")?,
                inside: VecDeque::new(),
                key: true,
                said: false,
            }) as Box<dyn LiveEncoder>,
        )
    })
}

struct Fake {
    /// 늘 읽을 수 있다
    ready: File,
    inside: VecDeque<Step>,
    key: bool,
    said: bool,
}

#[derive(Clone, Copy)]
enum Step {
    Freed(usize),
    Unit(bool, u64),
}

impl LiveEncoder for Fake {
    fn waker(&self) -> BorrowedFd<'_> {
        self.ready.as_fd()
    }

    fn submit(&mut self, index: usize, _: Picture<'_>, at_us: u64) -> io::Result<()> {
        self.inside.push_back(Step::Freed(index));
        let skipped = bench(|bench| {
            let skipped = bench.skip > 0;
            bench.skip = bench.skip.saturating_sub(1);
            skipped
        });
        if !skipped {
            self.inside.push_back(Step::Unit(std::mem::take(&mut self.key), at_us));
        }
        Ok(())
    }

    fn event(&mut self) -> io::Result<Option<Event<'_>>> {
        let (hold, fail) = bench(|bench| (bench.hold, std::mem::take(&mut bench.fail)));
        if fail {
            return Err(io::Error::other("broken"));
        }
        if hold {
            return Ok(None);
        }
        if !self.inside.is_empty() && !std::mem::replace(&mut self.said, true) {
            return Ok(Some(Event::Config(CONFIG)));
        }
        Ok(self.inside.pop_front().map(|step| match step {
            Step::Freed(index) => Event::Freed(index),
            Step::Unit(true, at_us) => Event::Unit(KEY, at_us),
            Step::Unit(false, at_us) => Event::Unit(DELTA, at_us),
        }))
    }

    fn key_frame(&mut self) -> io::Result<()> {
        self.key = true;
        Ok(())
    }

    fn set_bitrate(&mut self, bitrate: u32) -> io::Result<()> {
        bench(|bench| bench.bitrates.push(bitrate));
        Ok(())
    }
}

impl Drop for Fake {
    fn drop(&mut self) {
        bench(|bench| bench.closed += 1);
    }
}
