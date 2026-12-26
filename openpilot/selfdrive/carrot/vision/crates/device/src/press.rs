//! 압축 칩에 장면을 넣고 압축된 것을 받는다. 칩이 없거나 멈추면 닫고, 사이를 두고 다시 연다.
//!
//! 칩은 camerad 의 버퍼를 옮기지 않고 읽는다. camerad 는 버퍼 18개를 돌려쓰므로 받은 장면은 0.85초 뒤에야 덮인다.
//! 여기서는 한 번에 [`INSIDE`]장까지만 맡기고 [`STUCK_AFTER`]보다 오래 쥐고 있으면 압축기를 닫으므로, 칩이 덮이는
//! 장면을 읽을 일이 없다.

use std::collections::VecDeque;
use std::io;
use std::os::fd::AsRawFd;
use std::time::{Duration, Instant};

use components::Eye;
use recorder::{Event, Layout, LiveEncoder, LivePlan, Picture, SLOTS};

const FPS: u32 = 20;
/// 새로 보기 시작한 사람은 따로 부르므로, 이것은 부르지 못했을 때를 위한 것이다.
const KEY_EVERY: u32 = 2 * FPS;
/// 칩이 한 번에 쥐는 장면. 보통은 다음 장면이 오기 전에 다 끝난다.
const INSIDE: usize = 3;
const _: () = assert!(INSIDE <= SLOTS as usize);
const STUCK_AFTER: Duration = Duration::from_millis(600);
/// 처음 한 장은 칩이 준비하느라 오래 걸릴 수 있다.
const WARM_UP: Duration = Duration::from_secs(3);
/// 다시 여는 사이. 실패할 때마다 두 배로 는다.
const SHORTEST_PAUSE: Duration = Duration::from_secs(1);
const LONGEST_PAUSE: Duration = Duration::from_secs(30);

const BITRATE: u32 = 1_500_000;
const LOWEST_BITRATE: u32 = 300_000;
const HIGHEST_BITRATE: u32 = 5_000_000;

type Open = fn(&LivePlan) -> io::Result<Box<dyn LiveEncoder>>;

/// 칩에 넣은 장면. 나올 때 함께 돌려받는다.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Shown {
    pub number: u32,
    pub eye: Eye,
    /// 찍은 시각
    pub end_ns: u64,
}

/// 칩에서 나온 것.
#[derive(Debug)]
pub enum Pressed<'a> {
    /// 이다음 장면들의 크기와 SPS·PPS. 바뀌었을 때만 온다
    Format {
        size: [u32; 2],
        config: &'a [u8],
    },
    Picture {
        shown: Shown,
        key: bool,
        unit: &'a [u8],
    },
}

pub struct Press {
    open: Open,
    live: Option<Live>,
    bitrate: u32,
    key_wanted: bool,
    /// 마지막으로 알린 형식
    format: Option<([u32; 2], Vec<u8>)>,
    pause: Duration,
    retry_at: Instant,
}

struct Live {
    encoder: Box<dyn LiveEncoder>,
    plan: LivePlan,
    /// 칩이 장면을 읽고 있는 자리
    slots: [bool; INSIDE],
    /// 지금까지 장면을 준 카메라
    known: [Option<Eye>; 2],
    /// 넣었지만 나오지 않은 장면
    waiting: VecDeque<Shown>,
    eye: Eye,
    /// 칩이 마지막으로 무언가 한 때. 비어 있다가 넣은 때이기도 하다
    moved: Instant,
    /// SPS·PPS 가 왔다
    ready: bool,
    warm: bool,
}

impl Press {
    pub fn new(open: Open) -> Self {
        Self {
            open,
            live: None,
            bitrate: BITRATE,
            key_wanted: false,
            format: None,
            pause: SHORTEST_PAUSE,
            retry_at: Instant::now(),
        }
    }

    pub fn is_open(&self) -> bool {
        self.live.is_some()
    }

    /// 칩이 쥔 장면이 있다.
    pub fn busy(&self) -> bool {
        self.live.as_ref().is_some_and(Live::busy)
    }

    /// 칩에 이 카메라의 버퍼를 넣은 적이 있다. 카메라를 다시 이으려면 먼저 닫아야 한다.
    pub fn knows(&self, eye: Eye) -> bool {
        self.live.as_ref().is_some_and(|live| live.known.contains(&Some(eye)))
    }

    /// 칩이 아는 버퍼를 모두 잊게 한다. 다음 장면에서 바로 다시 연다.
    pub fn close(&mut self) {
        self.live = None;
    }

    pub fn want_key(&mut self) {
        self.key_wanted = true;
    }

    pub fn set_bitrate(&mut self, bitrate: u32) {
        let bitrate = bitrate.clamp(LOWEST_BITRATE, HIGHEST_BITRATE);
        if bitrate == std::mem::replace(&mut self.bitrate, bitrate) {
            return;
        }
        if let Some(live) = &mut self.live {
            // 바꾸지 못하면 다음에 열 때 쓴다. 까닭은 recorder 가 적는다.
            let _ = live.encoder.set_bitrate(bitrate);
        }
    }

    /// 장면을 칩에 맡긴다. 칩이 밀려 있으면 이 장면은 건너뛴다. 압축기가 없으면 때가 되었을 때 연다.
    pub fn feed(&mut self, layout: Layout, picture: Picture<'_>, shown: Shown) -> io::Result<()> {
        let plan = plan(layout, self.bitrate);
        // 비트 수는 연 뒤에도 바뀐다.
        let same = |live: &Live| LivePlan { bitrate: plan.bitrate, ..live.plan } == plan;
        if self.live.as_ref().is_some_and(|live| !same(live)) {
            self.live = None;
        }
        if self.live.is_none() {
            if Instant::now() < self.retry_at {
                return Ok(());
            }
            let encoder = (self.open)(&plan).map_err(|error| self.rest(error))?;
            self.live = Some(Live::new(encoder, plan, shown.eye));
            // 첫 장은 늘 혼자 풀린다.
            self.key_wanted = false;
        }
        let Some(live) = &mut self.live else { return Ok(()) };
        let Some(slot) = live.slots.iter().position(|taken| !taken) else { return Ok(()) };
        if std::mem::take(&mut self.key_wanted) || live.eye != shown.eye {
            // 안 되어도 KEY_EVERY 안에는 온다.
            let _ = live.encoder.key_frame();
        }
        // 카메라의 시각은 멈췄다 이어질 수 있다. 번호로 만든 고른 시각을 쓴다.
        let result = live.encoder.submit(slot, picture, at_us(shown.number));
        if let Err(error) = result {
            return Err(self.rest(error));
        }
        if !live.busy() {
            live.moved = Instant::now();
        }
        live.eye = shown.eye;
        live.known[shown.eye as usize] = Some(shown.eye);
        live.slots[slot] = true;
        live.waiting.push_back(shown);
        Ok(())
    }

    /// 칩이 무언가 할 때까지 잔다.
    pub fn wait(&self, longest: Duration) {
        let Some(live) = &self.live else { return };
        let mut one = libc::pollfd {
            fd: live.encoder.waker().as_raw_fd(),
            events: libc::POLLIN | libc::POLLOUT,
            revents: 0,
        };
        // 오류는 이어서 부르는 `take`가 알아챈다.
        // SAFETY: 한 칸을 주고 한 칸이라고 적었다.
        unsafe { libc::poll(&mut one, 1, longest.as_millis() as i32) };
    }

    /// 칩에서 나온 것을 모두 넘긴다. 오류면 압축기는 닫혔다.
    pub fn take(&mut self, mut each: impl FnMut(Pressed<'_>)) -> io::Result<()> {
        let Some(live) = &mut self.live else { return Ok(()) };
        let result = live.drain(&mut self.format, &mut each);
        if live.warm {
            self.pause = SHORTEST_PAUSE;
        }
        result.map_err(|error| self.rest(error))
    }

    /// 닫고, 다시 열기까지 쉰다.
    fn rest(&mut self, error: io::Error) -> io::Error {
        self.live = None;
        self.retry_at = Instant::now() + self.pause;
        self.pause = (self.pause * 2).min(LONGEST_PAUSE);
        error
    }
}

impl Live {
    fn new(encoder: Box<dyn LiveEncoder>, plan: LivePlan, eye: Eye) -> Self {
        Self {
            encoder,
            plan,
            slots: [false; INSIDE],
            known: [None; 2],
            waiting: VecDeque::new(),
            eye,
            moved: Instant::now(),
            ready: false,
            warm: false,
        }
    }

    fn busy(&self) -> bool {
        !self.waiting.is_empty() || self.slots.contains(&true)
    }

    fn drain(
        &mut self,
        format: &mut Option<([u32; 2], Vec<u8>)>,
        each: &mut impl FnMut(Pressed<'_>),
    ) -> io::Result<()> {
        while let Some(event) = self.encoder.event()? {
            self.moved = Instant::now();
            match event {
                Event::Freed(slot) => {
                    if let Some(slot) = self.slots.get_mut(slot) {
                        *slot = false;
                    }
                }
                Event::Config(config) => {
                    self.ready = true;
                    let size = [self.plan.out_width, self.plan.out_height];
                    if !format.as_ref().is_some_and(|(before, old)| *before == size && old == config) {
                        *format = Some((size, config.to_vec()));
                        each(Pressed::Format { size, config });
                    }
                }
                Event::Unit(unit, at) => {
                    // 칩이 건너뛴 장면이 앞에 남아 있을 수 있다.
                    let shown = loop {
                        match self.waiting.pop_front() {
                            Some(shown) if at_us(shown.number) == at => break shown,
                            Some(_) => {}
                            None => return Err(io::Error::other("the encoder gave an unknown picture")),
                        }
                    };
                    let Some(key) = is_key(unit) else { continue };
                    if !self.ready {
                        return Err(io::Error::other("the encoder gave no parameter sets"));
                    }
                    self.warm = true;
                    each(Pressed::Picture { shown, key, unit });
                }
                Event::End => return Err(io::Error::other("the encoder ended")),
            }
        }
        let patience = if self.warm { STUCK_AFTER } else { WARM_UP };
        if self.busy() && self.moved.elapsed() >= patience {
            return Err(io::Error::new(io::ErrorKind::TimedOut, "the encoder got stuck"));
        }
        Ok(())
    }
}

fn at_us(number: u32) -> u64 {
    u64::from(number) * 1_000_000 / u64::from(FPS)
}

fn plan(Layout { width, height, stride, uv_offset, .. }: Layout, bitrate: u32) -> LivePlan {
    let [out_width, out_height] = shrunk([width, height]);
    LivePlan {
        width,
        height,
        stride,
        uv_offset,
        out_width,
        out_height,
        fps: FPS,
        bitrate,
        key_every: KEY_EVERY,
    }
}

/// 내보낼 크기. 센서의 모양을 지킨다. 1928 × 1208 은 964 × 604, 1344 × 760 은 1008 × 570 이다.
fn shrunk(size: [u32; 2]) -> [u32; 2] {
    size.map(|length| if size[0] <= 1344 { length * 3 / 4 } else { length / 2 } & !1)
}

/// 장면이 혼자 풀리는지. 장면이 없으면 없다.
fn is_key(unit: &[u8]) -> Option<bool> {
    let mut rest = unit;
    while let Some(at) = rest.windows(3).position(|three| three == [0, 0, 1]) {
        rest = &rest[at + 3..];
        match rest.first()? & 31 {
            5 => return Some(true),
            1 => return Some(false),
            _ => {}
        }
    }
    None
}

#[cfg(test)]
pub mod testing;
#[cfg(test)]
mod tests;
