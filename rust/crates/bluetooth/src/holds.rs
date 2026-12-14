use crate::types::{HoldSource, Seconds, Token};
use indexmap::IndexMap;

pub(crate) struct Hold {
    pub token: Token,
    pub started: Seconds,
    pub last: Option<Seconds>,
    pub expired: bool,
    /// Fired on press as an immediate short token.
    pub short_fired: bool,
    /// The long gesture is blocked (not in D, a pedal, a car button); a
    /// short press still fires.
    pub cancelled: bool,
}

impl Hold {
    /// Releasing it still counts as a short press: it never fired or
    /// expired, and it is not a long press that was blocked.
    pub fn short_release(&self, duration: f64) -> bool {
        self.last.is_none()
            && !self.expired
            && !self.short_fired
            && !(self.cancelled && duration >= 0.7)
    }
}

pub(crate) fn update(
    holds: &mut IndexMap<HoldSource, Hold>,
    source: HoldSource,
    token: Option<Token>,
    started: Seconds,
) {
    let mut cancelled = false;
    if let Some(previous) = holds.get_mut(&source) {
        if Some(&previous.token) != token.as_ref() {
            if previous.last.is_some() || previous.expired || previous.short_fired {
                previous.expired = true;
                return;
            }
            // A touch that turns from tap to swipe keeps its cancel: it may
            // still fire short, never long.
            cancelled = previous.cancelled;
            holds.shift_remove(&source);
        }
    }
    if !holds.contains_key(&source) {
        if let Some(token) = token {
            holds.insert(
                source,
                Hold {
                    token,
                    started,
                    last: None,
                    expired: false,
                    short_fired: false,
                    cancelled,
                },
            );
        }
    }
}
