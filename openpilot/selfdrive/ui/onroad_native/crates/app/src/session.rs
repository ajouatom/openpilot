//! 파이썬 스레드와 그리는 스레드가 주고받는 것. 파이썬이 기다릴 때는 반드시 제한 시간을 둔다.

use std::collections::VecDeque;
use std::os::fd::{OwnedFd, RawFd};
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::sync::{Arc, Condvar, Mutex, MutexGuard, PoisonError};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use crate::Failure;
use crate::stats::Stats;

/// 파이썬에 알릴 일.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event {
    /// 설정을 연다. 참이면 토글 화면
    Settings {
        toggles: bool,
    },
    CarrotWeb,
    Failed(Failure),
    Touched,
    Experimental,
}

/// 그리는 스레드에 바라는 것.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Wanted {
    /// 화면은 놓고 메시지만 받는다
    Rest,
    /// 이 DRM fd 로 그린다. PC 에서는 음수
    Draw(RawFd),
    Stop,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum State {
    /// 글꼴과 그림을 읽는 중
    Loading,
    Resting,
    Drawing,
    Failed(Failure),
}

struct Board {
    wanted: Wanted,
    state: State,
    events: VecDeque<Event>,
    stats: Stats,
    /// 아직 전하지 않은 녹화 요청. 안쪽이 `None`이면 끄라는 것이다
    record: Option<Option<OwnedFd>>,
    /// 마지막으로 화면이 정말 나간 때. `Drawing`일 때만 뜻이 있다
    shown_at: Instant,
}

/// 파이썬이 잠시 멈춰도 쌓이는 일이 끝없이 늘지 않게 한다. 넘치면 오래된 것부터 버린다.
const MAX_EVENTS: usize = 16;

/// 그리는 동안 이만큼 새 화면이 나가지 않으면 멈춘 것으로 본다. GPU 가 늦는 것은 `Panel`이 먼저 알아채므로 그보다
/// 길어야 한다. 첫 화면은 [`READY_TIMEOUT`]이 따로 본다.
const STUCK_AFTER: Duration = Duration::from_millis(if cfg!(test) { 500 } else { 2500 });

/// 프로세스 전체가 멈췄다 깨어나면 기다리는 쪽이 먼저 돌 수 있다. 그리는 스레드에 이만큼 틈을 주고 다시 본다.
const SECOND_LOOK: Duration = Duration::from_millis(200);

/// 두 스레드가 함께 보는 판.
pub struct Desk {
    board: Mutex<Board>,
    changed: Condvar,
}

impl Desk {
    fn new() -> Self {
        Self {
            board: Mutex::new(Board {
                wanted: Wanted::Rest,
                state: State::Loading,
                events: VecDeque::with_capacity(MAX_EVENTS),
                stats: Stats::default(),
                record: None,
                shown_at: Instant::now(),
            }),
            changed: Condvar::new(),
        }
    }

    fn board(&self) -> MutexGuard<'_, Board> {
        // 값은 통째로 바꿔 넣으므로 쥔 채로 죽었어도 반쯤 바뀐 값은 없다.
        self.board.lock().unwrap_or_else(PoisonError::into_inner)
    }

    fn change<T>(&self, change: impl FnOnce(&mut Board) -> T) -> T {
        let out = change(&mut self.board());
        self.changed.notify_all();
        out
    }

    pub fn wanted(&self) -> Wanted {
        self.board().wanted
    }

    /// 쉬라는 말이 바뀔 때까지, 길어도 `timeout`만큼 잔다.
    pub fn wait_for_call(&self, timeout: Duration) {
        let resting = |board: &mut Board| board.wanted == Wanted::Rest;
        let waited = self.changed.wait_timeout_while(self.board(), timeout, resting);
        drop(waited.unwrap_or_else(PoisonError::into_inner));
    }

    /// 그사이 온 녹화 요청.
    pub fn record(&self) -> Option<Option<OwnedFd>> {
        self.board().record.take()
    }

    /// 화면을 쥐고 있지 않다.
    pub fn resting(&self) {
        self.reach(State::Resting);
    }

    /// 화면을 한 장 내보냈다.
    pub fn drawing(&self) {
        self.board().shown_at = Instant::now();
        self.reach(State::Drawing);
    }

    /// 매 화면 불리므로 바뀔 때만 깨운다.
    fn reach(&self, state: State) {
        if self.board().state != state {
            self.change(|board| board.state = state);
        }
    }

    pub fn send(&self, event: Event) {
        self.change(|board| {
            if board.events.len() == MAX_EVENTS {
                board.events.pop_front();
            }
            board.events.push_back(event);
        });
    }

    pub fn keep_stats(&self, stats: Stats) {
        self.board().stats = stats;
    }

    fn fail(&self, failure: Failure) {
        self.change(|board| {
            board.state = State::Failed(failure);
            // 실패 앞에 쌓인 일은 이미 뜻이 없다.
            board.events.clear();
            board.events.push_back(Event::Failed(failure));
        });
    }

    /// 상태가 `goal`이 될 때까지 기다린다.
    fn wait_for(&self, goal: State, timeout: Duration) -> Result<(), Failure> {
        let waiting = |board: &mut Board| board.state != goal && !matches!(board.state, State::Failed(_));
        let (board, _) = self
            .changed
            .wait_timeout_while(self.board(), timeout, waiting)
            .unwrap_or_else(PoisonError::into_inner);
        match board.state {
            State::Failed(failure) => Err(failure),
            state if state == goal => Ok(()),
            _ => Err(Failure::Timeout),
        }
    }

    /// 드라이버나 소켓에 붙잡힌 스레드는 스스로 실패를 알리지 못하므로 기다리는 쪽이 알아낸다.
    fn stuck(&self) -> bool {
        let silent = || {
            let board = self.board();
            board.state == State::Drawing && board.shown_at.elapsed() >= STUCK_AFTER
        };
        silent() && {
            std::thread::sleep(SECOND_LOOK);
            silent()
        }
    }
}

/// 그리는 스레드 하나와 그 판.
pub struct Session {
    desk: Arc<Desk>,
    thread: Option<JoinHandle<()>>,
}

/// 글꼴과 그림을 읽는 데, 그리고 GPU 준비에서 첫 화면까지. 넘으면 기존 UI 로 간다.
const READY_TIMEOUT: Duration = Duration::from_secs(3);

impl Session {
    /// `work`가 준비를 마치고 쉴 때까지 기다린다. `work`는 [`Wanted::Stop`]을 볼 때까지 돈다.
    /// 제때 못 하면 스레드를 기다리지 않고 버린다. 스레드는 [`Wanted::Stop`]을 보고 화면을 열지 않은 채 끝난다.
    pub fn open(work: impl FnOnce(&Desk) -> Result<(), Failure> + Send + 'static) -> Result<Self, Failure> {
        let desk = Arc::new(Desk::new());
        let shared = Arc::clone(&desk);
        let body = move || {
            let result = catch_unwind(AssertUnwindSafe(|| work(&shared))).unwrap_or(Err(Failure::Panic));
            if let Err(failure) = result {
                shared.fail(failure);
            }
        };
        let thread = thread::Builder::new().name("onroad-render".into()).spawn(body);
        let mut session = Self { desk, thread: Some(thread.map_err(|_| Failure::Thread)?) };
        if let Err(failure) = session.desk.wait_for(State::Resting, READY_TIMEOUT) {
            if failure == Failure::Timeout {
                session.thread = None;
            }
            return Err(failure);
        }
        Ok(session)
    }

    pub fn draw(&self, fd: RawFd) -> Result<(), Failure> {
        self.desk.change(|board| {
            board.wanted = Wanted::Draw(fd);
            // 지난번 화면에서 누른 것을 이제 하면 닫은 설정이 다시 열린다. 실패는 꼭 알려야 하므로 남긴다.
            board.events.retain(|event| matches!(event, Event::Failed(_)));
        });
        self.desk.wait_for(State::Drawing, READY_TIMEOUT)
    }

    pub fn rest(&self, timeout: Duration) -> Result<(), Failure> {
        self.desk.change(|board| board.wanted = Wanted::Rest);
        self.desk.wait_for(State::Resting, timeout)
    }

    /// 다음 화면부터 녹화하거나 그만둔다. 기다리지 않는다.
    pub fn record(&self, socket: Option<OwnedFd>) {
        self.desk.board().record = Some(socket);
    }

    /// 그리는 스레드가 멈췄으면 [`Failure::Timeout`]으로 실패한 일을 준다.
    pub fn wait_event(&self, timeout: Duration) -> Option<Event> {
        let empty = |board: &mut Board| board.events.is_empty();
        let waited = self.desk.changed.wait_timeout_while(self.desk.board(), timeout, empty);
        let event = waited.unwrap_or_else(PoisonError::into_inner).0.events.pop_front();
        event.or_else(|| self.desk.stuck().then_some(Event::Failed(Failure::Timeout)))
    }

    pub fn stats(&self) -> (Stats, Option<Failure>) {
        let board = self.desk.board();
        let failure = if let State::Failed(failure) = board.state { Some(failure) } else { None };
        (board.stats, failure)
    }
}

impl Drop for Session {
    fn drop(&mut self) {
        self.desk.change(|board| board.wanted = Wanted::Stop);
        if let Some(thread) = self.thread.take() {
            // 스레드 안의 패닉은 이미 실패로 바꿔 두었다.
            let _ = thread.join();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SOON: Duration = Duration::from_millis(500);

    /// 화면 없이 바라는 대로 상태만 바꾸는 일꾼.
    fn follow(desk: &Desk) -> Result<(), Failure> {
        loop {
            match desk.wanted() {
                Wanted::Stop => return Ok(()),
                Wanted::Rest => desk.resting(),
                Wanted::Draw(_) => desk.drawing(),
            }
            thread::sleep(Duration::from_millis(1));
        }
    }

    #[test]
    fn the_display_goes_back_and_forth() {
        let session = Session::open(follow).unwrap();
        for _ in 0..3 {
            session.draw(-1).unwrap();
            session.rest(SOON).unwrap();
        }
    }

    #[test]
    fn a_sleeping_thread_wakes_for_the_first_call_and_for_the_end() {
        let work = |desk: &Desk| {
            desk.resting();
            desk.wait_for_call(Duration::MAX);
            follow(desk)
        };
        let start = Instant::now();
        Session::open(work).unwrap().draw(-1).unwrap();
        // 한 번도 부르지 않고 버려도 스레드가 끝나야 돌아온다.
        drop(Session::open(work).unwrap());
        assert!(start.elapsed() < SOON);
    }

    #[test]
    fn a_failure_while_loading_stops_the_session_from_opening() {
        let opened = Session::open(|_: &Desk| Err(Failure::Assets));
        assert_eq!(opened.err(), Some(Failure::Assets));
    }

    #[test]
    fn a_panic_becomes_one_failed_event() {
        let work = |desk: &Desk| {
            desk.resting();
            while desk.wanted() == Wanted::Rest {
                thread::sleep(Duration::from_millis(1));
            }
            desk.send(Event::Touched);
            panic!("시험");
        };
        let session = Session::open(work).unwrap();
        assert_eq!(session.draw(-1), Err(Failure::Panic));
        assert_eq!(session.wait_event(SOON), Some(Event::Failed(Failure::Panic)));
        assert_eq!(session.wait_event(Duration::ZERO), None);
        assert_eq!(session.stats().1, Some(Failure::Panic));
    }

    #[test]
    fn a_stuck_thread_is_reported_and_not_waited_for() {
        let work = |desk: &Desk| {
            desk.resting();
            while desk.wanted() == Wanted::Rest {
                thread::sleep(Duration::from_millis(1));
            }
            desk.drawing();
            while desk.wanted() != Wanted::Stop {
                thread::sleep(Duration::from_millis(1));
            }
            Ok(())
        };
        let session = Session::open(work).unwrap();
        session.draw(-1).unwrap();
        assert_eq!(session.rest(Duration::from_millis(20)), Err(Failure::Timeout));
    }

    #[test]
    fn a_renderer_that_stops_showing_pictures_is_a_failure() {
        let work = |desk: &Desk| {
            desk.resting();
            while desk.wanted() == Wanted::Rest {
                thread::sleep(Duration::from_millis(1));
            }
            // 두 장 사이가 벌어져도 한계 안이면 괜찮다.
            for _ in 0..2 {
                desk.drawing();
                thread::sleep(STUCK_AFTER / 2);
            }
            desk.drawing();
            while desk.wanted() != Wanted::Stop {
                thread::sleep(Duration::from_millis(1));
            }
            Ok(())
        };
        let session = Session::open(work).unwrap();
        session.draw(-1).unwrap();
        let start = Instant::now();
        let event = loop {
            if let Some(event) = session.wait_event(Duration::from_millis(20)) {
                break event;
            }
        };
        assert_eq!(event, Event::Failed(Failure::Timeout));
        assert!((STUCK_AFTER * 2..STUCK_AFTER * 3).contains(&start.elapsed()));
    }

    #[test]
    fn resting_is_not_being_stuck() {
        let session = Session::open(follow).unwrap();
        session.draw(-1).unwrap();
        session.rest(SOON).unwrap();
        assert_eq!(session.wait_event(STUCK_AFTER + SOON), None);
        session.draw(-1).unwrap();
        assert_eq!(session.wait_event(Duration::ZERO), None);
    }

    #[test]
    fn a_thread_that_never_gets_ready_is_not_waited_for() {
        let start = Instant::now();
        let opened = Session::open(|_: &Desk| {
            thread::sleep(READY_TIMEOUT * 10);
            Ok(())
        });
        assert_eq!(opened.err(), Some(Failure::Timeout));
        assert!(start.elapsed() < READY_TIMEOUT + SOON);
    }

    #[test]
    fn drawing_again_forgets_old_touches_but_not_a_failure() {
        let session = Session::open(follow).unwrap();
        session.desk.send(Event::CarrotWeb);
        session.draw(-1).unwrap();
        assert_eq!(session.wait_event(Duration::ZERO), None);
        session.desk.fail(Failure::Gpu);
        session.desk.send(Event::CarrotWeb);
        let _ = session.draw(-1);
        assert_eq!(session.wait_event(Duration::ZERO), Some(Event::Failed(Failure::Gpu)));
        assert_eq!(session.wait_event(Duration::ZERO), None);
    }

    #[test]
    fn old_events_are_dropped_first() {
        let desk = Desk::new();
        desk.send(Event::Experimental);
        for _ in 0..MAX_EVENTS {
            desk.send(Event::Touched);
        }
        let events = &desk.board().events;
        assert!(events.len() == MAX_EVENTS && !events.contains(&Event::Experimental));
    }
}
