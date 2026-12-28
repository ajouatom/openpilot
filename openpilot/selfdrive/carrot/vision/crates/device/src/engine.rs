//! 첫 스레드의 한 바퀴: 장면을 칩에 넣고, 나온 것에 그 장면의 값을 붙여 보낸다.

use std::error::Error;
use std::io;
use std::thread;
use std::time::{Duration, Instant};

use components::Eye;
use ingest::{CameraFrame, CameraStream};
use model::{Device, UiSnapshot};
use recorder::{Layout, Picture};
use wire::packet::{Packet, Shot, State};

use crate::brightness;
use crate::eyes::Eyes;
use crate::feed::Feed;
use crate::numbers::Numbers;
use crate::options::Subject;
use crate::orders::Orders;
use crate::outbox::Outbox;
use crate::press::{Press, Pressed, Shown};

/// 카메라 장면 사이의 시간.
const PERIOD: Duration = Duration::from_millis(50);
/// 카메라가 이만큼 조용하면 장면을 기다리지 않고 값만 보낸다.
const LATE: Duration = Duration::from_millis(100);
/// 이만큼 조용하면 카메라가 없다고 알린다.
const GONE: Duration = Duration::from_secs(1);
/// 칩이 압축하는 동안에도 이만큼마다 새 장면을 본다.
const PRESSING: Duration = Duration::from_millis(10);
/// 밝기는 천천히 바뀐다. 장면 이만큼마다 한 번 잰다.
const BRIGHTNESS_EVERY: u32 = 10;

pub struct Engine {
    subject: Subject,
    /// 카메라의 버퍼를 읽으므로 `eyes`보다 먼저 버려져야 한다
    press: Press,
    eyes: Eyes,
    feed: Feed,
    desk: Desk,
    numbers: Numbers,
    ignition: Ignition,
    /// 카메라가 마지막으로 장면을 준 때
    seen: Instant,
    /// 그때까지 장면이 없으면 값만 보낸다
    due: Instant,
}

impl Engine {
    pub fn open(
        subject: Subject,
        device: Device,
        press: Press,
        outbox: Outbox,
    ) -> Result<Self, Box<dyn Error>> {
        let (stream, settings) = match subject {
            Subject::Road => (CameraStream::Road, true),
            Subject::Driver => (CameraStream::Driver, false),
        };
        let feed = Feed::open(device, settings)
            .map_err(|error| format!("cannot subscribe to the messages: {error}"))?;
        let now = Instant::now();
        Ok(Self {
            subject,
            press,
            eyes: Eyes::open(stream),
            feed,
            desk: Desk { device, outbox, state: None, values: Vec::new() },
            numbers: Numbers::default(),
            ignition: Ignition { started: now, sent: None },
            seen: now,
            due: now,
        })
    }

    /// 서버가 소켓을 닫거나 끝내라고 할 때까지 돈다.
    pub fn run(&mut self, orders: &Orders) {
        while !orders.stopped() {
            if let Some(bitrate) = orders.take_bitrate() {
                self.press.set_bitrate(bitrate);
            }
            if orders.take_key() {
                self.press.want_key();
            }
            // 다시 이으면 전의 버퍼는 모두 사라진다. 칩부터 그것을 잊게 한다.
            let lost = |eye| self.press.knows(eye) && !self.eyes.connected(eye);
            if lost(Eye::Road) || lost(Eye::Wide) {
                self.press.close();
            }
            if self.press.busy() {
                self.press.wait(PRESSING);
                self.send_pictures();
            }
            if !self.look() && !self.press.busy() {
                self.go_on_alone();
            }
            if self.subject == Subject::Driver {
                self.feed.snapshot(None);
                if let Some(on) = self.ignition.news(self.feed.ignition()) {
                    self.desk.send(&Packet::Ignition(on));
                }
            }
        }
    }

    /// 칩에서 나온 장면을 그 장면의 값과 함께 보낸다.
    fn send_pictures(&mut self) {
        let Self { subject, press, feed, desk, .. } = self;
        let mut dropped = false;
        let result = press.take(|pressed| match pressed {
            Pressed::Format { size: [width, height], config } => {
                desk.send(&Packet::Format { width: width as u16, height: height as u16, config });
            }
            Pressed::Picture { shown, key, unit } => {
                desk.tell(State::Ready, None);
                let snapshot = (*subject == Subject::Road).then(|| feed.snapshot(Some(shown.end_ns)));
                dropped |= !desk.picture(shot(shown, key), snapshot, unit);
            }
        });
        if dropped {
            press.want_key();
        }
        if let Err(error) = result {
            desk.tell(State::NoEncoder, Some(&error));
        }
    }

    /// 새 장면을 받아 칩에 넣는다. 장면이 왔으면 참이다.
    fn look(&mut self) -> bool {
        let Self { subject, press, eyes, feed, desk, numbers, .. } = self;
        let wait = match press.busy() {
            true => Duration::ZERO,
            false => self.due.saturating_duration_since(Instant::now()),
        };
        let wanted = match subject {
            Subject::Road => Eye::wanted(feed.last(), desk.device, eyes.shown()),
            Subject::Driver => Eye::Road,
        };
        let Some((eye, frame)) = eyes.look(wanted, wait) else { return false };
        let shown = Shown { number: numbers.camera(frame.frame_id), eye, end_ns: frame.end_ns };
        let picture = Picture { fd: frame.fd, memory: frame.memory() };
        if let Err(error) = press.feed(layout(&frame), picture, shown) {
            desk.tell(State::NoEncoder, Some(&error));
        }
        if *subject == Subject::Road {
            if frame.frame_id % BRIGHTNESS_EVERY == 0
                && let Some(brightness) = brightness::measure(&frame, eye)
            {
                feed.set_brightness(brightness);
            }
            if !press.is_open() {
                desk.values(shot(shown, false), feed.snapshot(None));
            }
        }
        self.seen = Instant::now();
        self.due = self.seen + LATE;
        true
    }

    /// 카메라 없이 한 장의 시간을 보낸다. 경고가 멈추지 않게 값은 이어서 보낸다.
    fn go_on_alone(&mut self) {
        let connected = self.eyes.connected(self.eyes.shown());
        if !connected || self.seen.elapsed() >= GONE {
            self.desk.tell(State::NoCamera, None);
        }
        // 이어진 카메라를 기다렸으면 이미 때가 되었다.
        thread::sleep(self.due.saturating_duration_since(Instant::now()));
        self.due = Instant::now() + PERIOD;
        if self.subject == Subject::Road {
            let shot = Shot { frame: self.numbers.tick(), ..Shot::default() };
            self.desk.values(shot, self.feed.snapshot(None));
        }
    }
}

fn layout(frame: &CameraFrame<'_>) -> Layout {
    Layout {
        width: frame.width as u32,
        height: frame.height as u32,
        stride: frame.stride as u32,
        uv_offset: frame.uv_offset as u32,
        len: frame.memory().len() as u32,
    }
}

fn shot(shown: Shown, key: bool) -> Shot {
    Shot { frame: shown.number, key, wide: shown.eye == Eye::Wide }
}

/// 보낼 묶음을 만드는 곳.
struct Desk {
    device: Device,
    outbox: Outbox,
    /// 마지막으로 알린 상태
    state: Option<State>,
    values: Vec<u8>,
}

impl Desk {
    /// 거짓이면 장면을 버렸으니 혼자 풀리는 장면이 필요하다.
    fn send(&self, packet: &Packet<'_>) -> bool {
        self.outbox.send(packet)
    }

    /// 상태가 바뀌었을 때만 보내고 적는다.
    fn tell(&mut self, state: State, why: Option<&io::Error>) {
        if self.state.replace(state) == Some(state) {
            return;
        }
        match why {
            Some(error) => eprintln!("vision: {state:?}: {error}"),
            None => eprintln!("vision: {state:?}"),
        }
        self.send(&Packet::State(state));
    }

    fn picture(&mut self, shot: Shot, snapshot: Option<&UiSnapshot>, unit: &[u8]) -> bool {
        self.values.clear();
        if let Some(snapshot) = snapshot {
            wire::encode(self.device, snapshot, &mut self.values);
        }
        self.send(&Packet::Picture { shot, values: &self.values, unit })
    }

    fn values(&mut self, shot: Shot, snapshot: &UiSnapshot) {
        self.values.clear();
        wire::encode(self.device, snapshot, &mut self.values);
        self.send(&Packet::Values { shot, values: &self.values });
    }
}

/// 운전자 카메라를 켜 둔 채로는 차가 출발하지 못한다. 서버는 이 소식이 끊기면 카메라를 놓는다.
struct Ignition {
    started: Instant,
    sent: Option<(bool, Instant)>,
}

impl Ignition {
    /// 판다가 없다고 보기까지.
    const NO_PANDA: Duration = Duration::from_millis(500);
    const AGAIN: Duration = Duration::from_secs(1);

    /// 지금 알려야 하면 그 값.
    fn news(&mut self, heard: Option<bool>) -> Option<bool> {
        let on = heard.or_else(|| (self.started.elapsed() >= Self::NO_PANDA).then_some(false))?;
        if self.sent.is_some_and(|(before, at)| before == on && at.elapsed() < Self::AGAIN) {
            return None;
        }
        self.sent = Some((on, Instant::now()));
        Some(on)
    }
}

#[cfg(test)]
mod tests;
