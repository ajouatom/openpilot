//! 충격 안내에 답하는 길. 화면 스레드는 맡기기만 하고 파일은 파일 스레드가 쓴다.

use std::io;
use std::sync::{Condvar, Mutex, MutexGuard, PoisonError};
use std::time::Instant;

use model::{ImpactFeedback, ImpactReply};
use serde_json::json;

use super::Params;

/// 아직 쓰지 않은 답 하나. 늦게 쓰느니 새 답만 쓴다.
#[derive(Default)]
pub(super) struct Mailbox {
    state: Mutex<State>,
    changed: Condvar,
}

#[derive(Default)]
struct State {
    waiting: Option<ImpactFeedback>,
    closed: bool,
}

pub(super) enum Next {
    Write(ImpactFeedback),
    /// 답 없이 시각이 됐다
    Due,
    Closed,
}

impl Mailbox {
    pub fn post(&self, feedback: ImpactFeedback) {
        let mut state = self.lock();
        let cancelled = state
            .waiting
            .is_some_and(|waiting| waiting.token == feedback.token && waiting.reply == ImpactReply::Cancel);
        if !cancelled {
            state.waiting = Some(feedback);
        }
        self.changed.notify_one();
    }

    pub fn close(&self) {
        self.lock().closed = true;
        self.changed.notify_one();
    }

    /// 답이 오거나 `due`가 될 때까지 기다린다. 닫혔어도 남은 답은 내준다.
    pub fn next(&self, due: Instant) -> Next {
        let mut state = self.lock();
        loop {
            if let Some(feedback) = state.waiting.take() {
                return Next::Write(feedback);
            }
            if state.closed {
                return Next::Closed;
            }
            let left = due.saturating_duration_since(Instant::now());
            if left.is_zero() {
                return Next::Due;
            }
            state = self.changed.wait_timeout(state, left).unwrap_or_else(PoisonError::into_inner).0;
        }
    }

    fn lock(&self) -> MutexGuard<'_, State> {
        self.state.lock().unwrap_or_else(PoisonError::into_inner)
    }
}

/// `impact_dashcam.py`가 적던 것과 같은 모양.
pub(super) fn write(memory: &Params, feedback: &ImpactFeedback) -> io::Result<()> {
    let token = feedback.token.as_str();
    let value = match feedback.reply {
        ImpactReply::Visible(at) => json!({ "token": token, "visible": at }),
        ImpactReply::Cancel => json!({ "token": token, "cancel": true }),
    };
    memory.put("ImpactDashcamFeedback", value.to_string().as_bytes())
}

#[cfg(test)]
mod tests {
    use std::fs;
    use std::time::Duration;

    use model::ImpactToken;

    use super::super::testing::Folder;
    use super::*;

    fn feedback(token: &str, reply: ImpactReply) -> ImpactFeedback {
        ImpactFeedback { token: ImpactToken::from(token).unwrap(), reply }
    }

    fn take(mailbox: &Mailbox) -> Option<ImpactFeedback> {
        match mailbox.next(Instant::now()) {
            Next::Write(feedback) => Some(feedback),
            Next::Due | Next::Closed => None,
        }
    }

    #[test]
    fn a_cancel_is_never_replaced_by_a_late_picture() {
        let mailbox = Mailbox::default();
        let (visible, cancel) =
            (feedback("1", ImpactReply::Visible(2.0)), feedback("1", ImpactReply::Cancel));
        mailbox.post(visible);
        mailbox.post(cancel);
        mailbox.post(visible);
        assert_eq!(take(&mailbox), Some(cancel));
        assert_eq!(take(&mailbox), None);
        let next = feedback("2", ImpactReply::Visible(3.0));
        mailbox.post(cancel);
        mailbox.post(next);
        assert_eq!(take(&mailbox), Some(next), "다음 안내의 답은 막지 않는다");
    }

    #[test]
    fn the_last_answer_is_written_before_closing() {
        let mailbox = Mailbox::default();
        mailbox.post(feedback("1", ImpactReply::Cancel));
        mailbox.close();
        assert!(take(&mailbox).is_some());
        assert!(matches!(mailbox.next(Instant::now() + Duration::from_secs(60)), Next::Closed));
    }

    #[test]
    fn answers_look_like_the_ones_python_wrote() {
        let folder = Folder::new("feedback");
        fs::create_dir(folder.0.join("d")).unwrap();
        let memory = Params::at(folder.0.join("d"));
        let read =
            || serde_json::from_slice::<serde_json::Value>(&memory.read("ImpactDashcamFeedback").unwrap());
        write(&memory, &feedback("17", ImpactReply::Visible(12.25))).unwrap();
        assert_eq!(read().unwrap(), json!({ "token": "17", "visible": 12.25 }));
        write(&memory, &feedback("17", ImpactReply::Visible(13.0))).unwrap();
        assert!(read().unwrap()["visible"].is_f64());
        write(&memory, &feedback("17", ImpactReply::Cancel)).unwrap();
        assert_eq!(read().unwrap(), json!({ "token": "17", "cancel": true }));
        let mut left: Vec<_> =
            fs::read_dir(&folder.0).unwrap().map(|entry| entry.unwrap().file_name()).collect();
        left.sort();
        assert_eq!(left, [".lock", "d"], "임시 파일이 남지 않는다");
    }

    #[test]
    fn a_missing_store_is_an_error() {
        let folder = Folder::new("no-store");
        let memory = Params::at(folder.0.join("params/d"));
        assert!(write(&memory, &feedback("1", ImpactReply::Cancel)).is_err());
    }
}
