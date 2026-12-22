//! The ELM327 text protocol, read-only (obd/elm327.py payload() and Elm).
//!
//! Request invariant: Elm sends AT commands (to the dongle itself), UDS 0x22 ReadDataByIdentifier from `read`, OBD
//! Mode 01 reads from `read_pid` (engine ECU, non-EV Hyundai/Kia), and from `request` only what `diag::check`
//! allows (0x22/0x19/Mode 01 reads, 0x14 FF FF FF while parked); anything else is refused before it reaches the car.
use crate::diag::{self, hex_body, unhex, CLEAR};

/// echo/linefeed/spaces/headers off, ISO 15765-4 11 bit 500k
pub const INIT: [&str; 7] = ["ATZ", "ATE0", "ATL0", "ATS0", "ATH0", "ATSP6", "ATCAF1"];

#[derive(Clone, Debug, PartialEq, thiserror::Error)]
pub enum Error {
    /// The request is not allowed; nothing was sent to the car.
    #[error("{0}")]
    Refused(String),
    /// The dongle link failed: obdd releases it and reconnects with backoff.
    #[error("{0}")]
    Link(String),
    /// The process was told to stop while waiting on the link: not a failure, the caller shuts down.
    #[error("stopped")]
    Stopped,
}

/// What obdd needs from a dongle link (BleLink on the device, a fake in tests).
pub trait Link {
    /// Radio on, find the picked dongle, connect. `status` lets obdd publish each stage.
    fn open(&mut self, status: &mut dyn FnMut(&'static str)) -> Result<(), Error>;
    /// Send one line; the reply text up to the '>' prompt, or what arrived within `wait` seconds.
    fn cmd(&mut self, text: &str, wait: f64) -> Result<String, Error>;
    /// Release the dongle (one BLE central at a time) so the phone app can use it. Safe after a partial open.
    fn close(&mut self);
    /// Undo the global changes this process made, once, when the feature stops.
    fn restore(&mut self);
    /// Whether the user has picked another dongle, or none, since open(): the connected one has to be let go.
    fn repicked(&mut self) -> bool {
        false
    }
    /// The dongle's name and MAC for the web tool (live.json); empty when not known.
    fn dongle(&self) -> (String, String) {
        (String::new(), String::new())
    }
}

/// ELM327 reply text -> bytes after the 62 xx xx echo, empty when absent.
///
/// The total length of a multi-frame reply counts the 3 echo bytes and trims the AA padding.
pub fn payload(reply: &str, req: &str) -> Vec<u8> {
    let (total, text) = hex_body(reply);
    let echo = format!("62{}", req.chars().skip(2).collect::<String>()).to_uppercase();
    let Some(i) = text.find(&echo) else {
        return Vec::new();
    };
    let mut bytes = unhex(&text[i + echo.len()..]);
    if let Some(total) = total.filter(|total| *total != 0) {
        // Python bytes[:total - 3]: a total below 3 counts back from the end.
        let end = if total >= 3 {
            total - 3
        } else {
            bytes.len().saturating_sub(3 - total)
        };
        bytes.truncate(end);
    }
    bytes
}

/// ELM327 protocol state on a link: the request header the dongle is set to.
#[derive(Debug, Default)]
pub struct Elm {
    header: Option<u16>,
}

impl Elm {
    pub fn init(link: &mut dyn Link) -> Result<Self, Error> {
        let mut reply = String::new();
        for command in INIT {
            reply = link.cmd(command, 3.0)?;
        }
        if !reply.contains("OK") {
            return Err(Error::Link(format!(
                "ELM327 init: '{}'",
                reply.escape_debug()
            )));
        }
        Ok(Self::default())
    }

    /// UDS 0x22 read -> payload after the echo.
    pub fn read(
        &mut self,
        link: &mut dyn Link,
        ecu: u16,
        req: &str,
        wait: f64,
    ) -> Result<Vec<u8>, Error> {
        if !diag::is_did_read(req) || !(0x700..=0x7F7).contains(&ecu) {
            return Err(Error::Refused(format!(
                "not a 0x22 read: {ecu:#x} '{}'",
                req.escape_debug()
            )));
        }
        Ok(payload(&self.send(link, ecu, req, wait, true)?, req))
    }

    /// SAE J1979 Mode 01 (current data) from an engine-side ECU (7E0..7E7) -> bytes after '41 pid', empty when absent.
    pub fn read_pid(
        &mut self,
        link: &mut dyn Link,
        ecu: u16,
        pid: u16,
        wait: f64,
    ) -> Result<Vec<u8>, Error> {
        if !(0x7E0..=0x7E7).contains(&ecu) || pid > 0xFF {
            return Err(Error::Refused(format!(
                "not a Mode 01 read: {ecu:#x} {pid}"
            )));
        }
        let req = format!("01{pid:02X}");
        Ok(diag::parse(&self.send(link, ecu, &req, wait, true)?, &req).unwrap_or_default())
    }

    /// Carrot Web diagnostic request -> raw reply text (`diag::parse` reads it). A clear is never re-sent.
    pub fn request(
        &mut self,
        link: &mut dyn Link,
        ecu: u16,
        req: &str,
        wait: f64,
        parked: bool,
    ) -> Result<String, Error> {
        diag::check(ecu, req, parked).map_err(Error::Refused)?;
        self.send(link, ecu, req, wait, req != CLEAR)
    }

    fn send(
        &mut self,
        link: &mut dyn Link,
        ecu: u16,
        req: &str,
        wait: f64,
        retry: bool,
    ) -> Result<String, Error> {
        if self.header != Some(ecu) {
            link.cmd(&format!("ATSH{ecu:03X}"), 0.8)?;
            link.cmd(&format!("ATCRA{:03X}", ecu + 8), 0.8)?; // replies come from ecu + 8
            self.header = Some(ecu);
        }
        let mut reply = link.cmd(req, wait)?;
        // seen on the first query after a header switch: retry once
        if retry && reply.replace(' ', "").to_uppercase().contains("CANERROR") {
            reply = link.cmd(req, wait)?;
        }
        Ok(reply)
    }
}

#[cfg(test)]
mod tests {
    //! obd/tests/test_decode.py (payload), test_obdd.py and test_diag.py (Elm), with the fake link.
    use super::*;
    use crate::{
        fake::{ice_replies, FakeLink},
        fixtures::r0924,
    };

    #[test]
    fn error_replies_give_no_payload() {
        for text in ["NO DATA", "CAN ERROR", "?", "", "7F2231", "STOPPED"] {
            assert!(payload(text, "22C00B").is_empty(), "{text}");
        }
    }

    #[test]
    fn single_frame_reply() {
        assert_eq!(payload("6201007F9407", "220100"), [0x7F, 0x94, 0x07]);
    }

    #[test]
    fn can_error_after_header_switch_is_retried_once() {
        let mut link = FakeLink::new(Vec::new());
        link.queued = ["CAN ERROR".to_owned(), r0924()[3].1.clone()].into();
        assert_eq!(
            Elm::default()
                .read(&mut link, 0x7A0, "22C00B", 2.0)
                .unwrap()
                .len(),
            33
        );
        assert_eq!(link.sent, ["ATSH7A0", "ATCRA7A8", "22C00B", "22C00B"]);
    }

    #[test]
    fn elm_refuses_anything_but_0x22_reads() {
        for (ecu, req) in [
            (0x7E4, "2E0101"),
            (0x7E4, "14FFFFFF"),
            (0x7E4, "1101"),
            (0x7E4, "22C00B\rATMA"),
            (0x100, "220101"),
        ] {
            let mut link = FakeLink::new(r0924());
            let refused = Elm::default().read(&mut link, ecu, req, 2.0);
            assert!(matches!(refused, Err(Error::Refused(_))), "{ecu:X} {req:?}");
            assert!(link.sent.is_empty());
        }
    }

    #[test]
    fn elm_mode01_only_to_engine_side_ecus() {
        for (ecu, pid) in [(0x7A0, 0x0C), (0x7E4 + 8, 0x0C), (0x7E0, 0x100)] {
            let mut link = FakeLink::new(r0924());
            let refused = Elm::default().read_pid(&mut link, ecu, pid, 2.0);
            assert!(matches!(refused, Err(Error::Refused(_))), "{ecu:X} {pid:X}");
            assert!(link.sent.is_empty());
        }
    }

    #[test]
    fn elm_mode01_payload_and_no_data() {
        let mut link = FakeLink::new(ice_replies());
        let mut elm = Elm::default();
        assert_eq!(
            elm.read_pid(&mut link, 0x7E0, 0x0C, 2.0).unwrap(),
            [0x0C, 0x80]
        );
        assert!(elm
            .read_pid(&mut link, 0x7E0, 0x11, 2.0)
            .unwrap()
            .is_empty()); // NO DATA
    }

    #[test]
    fn elm_request_refuses_before_sending() {
        let mut link = FakeLink::new(r0924());
        for req in ["2E0101AA", "1101", CLEAR] {
            let refused = Elm::default().request(&mut link, 0x7E4, req, 2.5, false);
            assert!(matches!(refused, Err(Error::Refused(_))), "{req}");
        }
        assert!(link.sent.is_empty());
    }

    #[test]
    fn init_needs_ok_and_a_failed_header_switch_is_sent_again() {
        let mut link = FakeLink::new(r0924());
        let mut elm = Elm::init(&mut link).unwrap();
        assert_eq!(link.sent, INIT);
        link.dead = true;
        assert_eq!(
            elm.read(&mut link, 0x7E4, "220101", 2.0),
            Err(Error::Link("dongle disconnected".into()))
        );
        link.dead = false;
        link.sent.clear();
        assert_eq!(
            elm.read(&mut link, 0x7E4, "220101", 2.0).unwrap().len(),
            0x3E - 3
        );
        assert_eq!(link.sent, ["ATSH7E4", "ATCRA7EC", "220101"]);
    }
}
