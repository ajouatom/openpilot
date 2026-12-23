//! 파이썬 스레드와 그리는 스레드가 주고받는 것. 기다릴 때는 반드시 제한 시간을 둔다.

use std::collections::VecDeque;
use std::os::fd::RawFd;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::sync::{Arc, Condvar, Mutex, MutexGuard, PoisonError};
use std::thread::{self, JoinHandle};
use std::time::Duration;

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
}

/// 파이썬이 잠시 멈춰도 쌓이는 일이 끝없이 늘지 않게 한다. 넘치면 오래된 것부터 버린다.
const MAX_EVENTS: usize = 16;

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

    /// 화면을 쥐고 있지 않다.
    pub fn resting(&self) {
        self.reach(State::Resting);
    }

    /// 첫 화면을 내보냈다.
    pub fn drawing(&self) {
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
        let session = Self { desk, thread: Some(thread.map_err(|_| Failure::Thread)?) };
        session.desk.wait_for(State::Resting, READY_TIMEOUT)?;
        Ok(session)
    }

    pub fn draw(&self, fd: RawFd) -> Result<(), Failure> {
        self.desk.change(|board| board.wanted = Wanted::Draw(fd));
        self.desk.wait_for(State::Drawing, READY_TIMEOUT)
    }

    pub fn rest(&self, timeout: Duration) -> Result<(), Failure> {
        self.desk.change(|board| board.wanted = Wanted::Rest);
        self.desk.wait_for(State::Resting, timeout)
    }

    pub fn wait_event(&self, timeout: Duration) -> Option<Event> {
        let empty = |board: &mut Board| board.events.is_empty();
        let waited = self.desk.changed.wait_timeout_while(self.desk.board(), timeout, empty);
        waited.unwrap_or_else(PoisonError::into_inner).0.events.pop_front()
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
