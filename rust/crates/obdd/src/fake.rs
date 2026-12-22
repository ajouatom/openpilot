//! ELM327 stand-in for the tests (obd/tests/test_obdd.py FakeLink and Clock): no BLE, no D-Bus.
use crate::{
    elm327::{Error, Link},
    fixtures::Replies,
};
use std::{
    cell::Cell,
    collections::{HashMap, VecDeque},
    rc::Rc,
};

/// Non-EV Hyundai/Kia: Mode 01 from the engine ECU.
pub fn ice_replies() -> Replies {
    [
        ("010C", "410C0C80"),
        ("0104", "410480"),
        ("0105", "41057B"),
        ("010F", "410F46"),
        ("012F", "412FFF"),
        ("0142", "41423A98"),
        ("0146", "414632"),
    ]
    .into_iter()
    .map(|(req, reply)| ((0x7E0, req.to_owned()), reply.to_owned()))
    .collect()
}

/// 0.25 s per command (about the 1.9 queries/s measured with header switches).
pub struct FakeLink {
    pub clock: Rc<Cell<f64>>,
    pub replies: HashMap<(u16, String), String>,
    /// Handed out first, in order, to whatever is asked.
    pub queued: VecDeque<String>,
    pub fail_open: u32,
    pub sent: Vec<String>,
    pub times: Vec<f64>,
    pub header: Option<u16>,
    pub dead: bool,
    pub repicked: bool,
    pub opened: u32,
    pub closed: u32,
    pub restored: u32,
}

impl FakeLink {
    pub fn new(replies: Replies) -> Self {
        Self {
            clock: Rc::new(Cell::new(1000.0)),
            replies: replies.into_iter().collect(),
            queued: VecDeque::new(),
            fail_open: 0,
            sent: Vec::new(),
            times: Vec::new(),
            header: None,
            dead: false,
            repicked: false,
            opened: 0,
            closed: 0,
            restored: 0,
        }
    }

    fn pass(&self, seconds: f64) {
        self.clock.set(self.clock.get() + seconds);
    }
}

impl Link for FakeLink {
    fn open(&mut self, status: &mut dyn FnMut(&'static str)) -> Result<(), Error> {
        self.opened += 1;
        self.repicked = false; // open() reads the pick
        status("radio");
        self.pass(1.5); // radio service start
        status("searching");
        if self.fail_open > 0 {
            self.fail_open -= 1;
            return Err(Error::Link("AA:BB:CC:DD:EE:FF not advertising".into()));
        }
        status("connecting");
        Ok(())
    }

    fn cmd(&mut self, text: &str, _wait: f64) -> Result<String, Error> {
        self.sent.push(text.to_owned());
        self.times.push(self.clock.get());
        self.pass(0.25);
        if self.dead {
            return Err(Error::Link("dongle disconnected".into()));
        }
        if let Some(header) = text.strip_prefix("ATSH") {
            self.header = u16::from_str_radix(header, 16).ok();
        }
        if text.starts_with("AT") {
            return Ok(if text == "ATZ" { "ELM327 v1.5" } else { "OK" }.into());
        }
        if let Some(reply) = self.queued.pop_front() {
            return Ok(reply);
        }
        let key = (self.header.unwrap_or(0), text.to_owned());
        Ok(self
            .replies
            .get(&key)
            .cloned()
            .unwrap_or_else(|| "NO DATA".into()))
    }

    fn close(&mut self) {
        self.closed += 1;
    }

    fn restore(&mut self) {
        self.restored += 1;
    }

    fn repicked(&mut self) -> bool {
        self.repicked
    }
}
