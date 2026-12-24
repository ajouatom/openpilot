//! The newest pictures, prepared once and shared by every viewer.
//!
//! A viewer is only a position in here. One that falls behind continues at the
//! newest key picture, so nobody's slow link costs memory or anybody else's time.
use super::SILENCE;
use crate::fmp4::{Config, TIMESCALE, fragment, initialization};
use axum::body::Bytes;
use cereal_bridge::RoadHeader;
use std::{collections::VecDeque, sync::Arc};
use tokio::time::Instant;

/// The camera's 20 pictures a second. A picture's place on the browser's timeline
/// is its camera frame ID, so the browser reads the ID back from the video time
/// and a new connection continues on the same timeline.
const PICTURE: u32 = TIMESCALE / 20;
/// The first byte of a message. The frame ID follows for a picture.
const FORMAT: u8 = 1;
const KEY: u8 = 2;
const DELTA: u8 = 3;
/// Pictures a viewer may be behind before the newest key picture is better.
const LATE: u64 = 6;
/// A frame ID this much lower is a restarted camera, not a late picture.
const REWIND: u32 = 64;
const MAX_PICTURES: usize = 128;
const MAX_BYTES: usize = 4 * 1024 * 1024;

struct Format {
    serial: u64,
    source: (Vec<u8>, u16, u16),
    config: Config,
    message: Bytes,
}

/// One encoder's stream, watched even while the other one is shown.
#[derive(Default)]
struct Feed {
    format: Option<Arc<Format>>,
    count: Option<u32>,
    /// Every picture since the last key picture has arrived.
    whole: bool,
    seen: Option<Instant>,
}

struct Picture {
    key: bool,
    format: Arc<Format>,
    message: Bytes,
}

#[derive(Default)]
pub(super) struct Window {
    vision: Feed,
    small: Feed,
    shows_small: bool,
    pictures: VecDeque<Picture>,
    bytes: usize,
    /// Number of pictures ever added. Positions never repeat.
    end: u64,
    formats: u64,
    last: Option<u32>,
    shown: Option<Instant>,
}

#[derive(Default)]
pub(super) struct Cursor {
    next: Option<u64>,
    format: u64,
}

fn recent(stamp: Option<Instant>) -> bool {
    stamp.is_some_and(|at| at.elapsed() < SILENCE)
}

impl Window {
    /// When Carrot Vision's own encoder last delivered.
    pub fn vision_seen(&self) -> Option<Instant> {
        self.vision.seen
    }

    pub fn shown(&self) -> Option<Instant> {
        self.shown
    }

    /// The reader restarted or stopped. Whatever comes next needs a key picture.
    pub fn interrupt(&mut self) {
        self.vision.whole = false;
        self.small.whole = false;
    }

    /// True once there is something new to send.
    pub fn receive(&mut self, header: RoadHeader, config: &[u8], data: &[u8]) -> bool {
        let RoadHeader {
            small,
            key,
            width,
            height,
            frame,
            count,
        } = header;
        let vision_alive = recent(self.vision.seen);
        let feed = if small {
            &mut self.small
        } else {
            &mut self.vision
        };
        let follows = feed.count.is_some_and(|last| last.wrapping_add(1) == count);
        feed.count = Some(count);
        feed.seen = Some(Instant::now());
        feed.whole = key || (feed.whole && follows);
        if key {
            let same = feed.format.as_ref().is_some_and(|format| {
                let (bytes, w, h) = &format.source;
                bytes == config && (*w, *h) == (width, height)
            });
            if !same {
                self.formats += 1;
                feed.format = prepare(self.formats, config, width, height);
            }
        }
        let Some(format) = feed.format.clone().filter(|_| feed.whole) else {
            return false;
        };
        // The small stream only bridges a silence of the real one.
        if small && vision_alive {
            return false;
        }
        match self.last {
            Some(last) if frame <= last && last - frame <= REWIND => {
                // The other encoder has shown this exposure already.
                feed.whole &= small != self.shows_small;
                return false;
            }
            Some(last) if frame <= last => {
                self.clear();
                if !key {
                    self.interrupt();
                    return false;
                }
            }
            _ => (),
        }
        if small != self.shows_small || self.pictures.is_empty() {
            if !key {
                return false;
            }
            self.shows_small = small;
        }
        let mut prefix = vec![if key { KEY } else { DELTA }];
        prefix.extend_from_slice(&frame.to_be_bytes());
        let time = u64::from(frame) * u64::from(PICTURE);
        let Ok(message) = fragment(prefix, &format.config, frame, time, PICTURE, data, key) else {
            self.interrupt();
            return false;
        };
        if key {
            self.keep_one_group();
        }
        if self.pictures.len() == MAX_PICTURES || self.bytes + message.len() > MAX_BYTES {
            // An encoder that sends no key pictures cannot be followed.
            self.clear();
            self.interrupt();
            return false;
        }
        self.bytes += message.len();
        self.end += 1;
        self.last = Some(frame);
        self.shown = Some(Instant::now());
        self.pictures.push_back(Picture {
            key,
            format,
            message: message.into(),
        });
        true
    }

    fn clear(&mut self) {
        self.pictures.clear();
        self.bytes = 0;
        self.last = None;
    }

    /// The newest group stays for viewers a few pictures behind the next one.
    fn keep_one_group(&mut self) {
        let start = self.pictures.iter().rposition(|p| p.key).unwrap_or(0);
        for picture in self.pictures.drain(..start) {
            self.bytes -= picture.message.len();
        }
    }

    pub fn next(&self, cursor: &mut Cursor) -> Option<Bytes> {
        // Never open with a picture from before a silence.
        if !recent(self.shown) {
            return None;
        }
        let first = self.end - self.pictures.len() as u64;
        let newest = first + self.pictures.iter().rposition(|p| p.key)? as u64;
        let at = match cursor.next {
            Some(at) if at >= first && (at >= newest || self.end - at <= LATE) => at,
            _ => newest,
        };
        let picture = self.pictures.get((at - first) as usize)?;
        if picture.format.serial != cursor.format {
            cursor.format = picture.format.serial;
            cursor.next = Some(at);
            return Some(picture.format.message.clone());
        }
        cursor.next = Some(at + 1);
        Some(picture.message.clone())
    }
}

fn prepare(serial: u64, bytes: &[u8], width: u16, height: u16) -> Option<Arc<Format>> {
    let config = Config::parse(bytes, width, height)
        .inspect_err(|error| eprintln!("road video: {error}"))
        .ok()?;
    let mime = config.mime.as_bytes();
    let mut message = vec![FORMAT, mime.len() as u8];
    message.extend_from_slice(mime);
    message.extend_from_slice(&initialization(&config));
    Some(Arc::new(Format {
        serial,
        source: (bytes.into(), width, height),
        config,
        message: message.into(),
    }))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fmp4::samples::{CONFIG, DELTA as SLICE, IDR};
    use std::time::Duration;

    struct Encoder {
        small: bool,
        frame: u32,
        count: u32,
    }

    impl Encoder {
        fn send(&mut self, window: &mut Window, key: bool) -> bool {
            self.frame += 1;
            self.count += 1;
            let header = RoadHeader {
                small: self.small,
                key,
                width: if self.small { 48 } else { 64 },
                height: 48,
                frame: self.frame,
                count: self.count,
            };
            let (config, data) = if key { (CONFIG, IDR) } else { (&[][..], SLICE) };
            window.receive(header, config, data)
        }
    }

    fn encoder(small: bool, frame: u32) -> Encoder {
        Encoder {
            small,
            frame,
            count: 0,
        }
    }

    /// The kind of every message that is ready, with the frame ID of pictures.
    fn read(window: &Window, cursor: &mut Cursor) -> Vec<(u8, u32)> {
        std::iter::from_fn(|| window.next(cursor))
            .map(|message| match message[0] {
                FORMAT => (FORMAT, 0),
                kind => (kind, u32::from_be_bytes(message[1..5].try_into().unwrap())),
            })
            .collect()
    }

    #[tokio::test(start_paused = true)]
    async fn everyone_starts_at_a_key_and_the_late_continue_at_the_next_one() {
        let mut window = Window::default();
        let mut camera = encoder(false, 100);
        // Joined in the middle of a group.
        assert!(!camera.send(&mut window, false));
        let (mut quick, mut slow) = (Cursor::default(), Cursor::default());
        assert!(read(&window, &mut quick).is_empty());
        assert!(camera.send(&mut window, true));
        assert_eq!(read(&window, &mut quick), [(FORMAT, 0), (KEY, 102)]);
        assert_eq!(window.next(&mut slow).unwrap()[0], FORMAT);
        assert_eq!(window.next(&mut slow).unwrap()[0], KEY);
        for _ in 0..4 {
            assert!(camera.send(&mut window, false));
        }
        assert!(camera.send(&mut window, true));
        // Five behind is still better read than skipped.
        let ids = [103, 104, 105, 106].map(|id| (DELTA, id));
        assert_eq!(
            read(&window, &mut quick),
            [&ids[..], &[(KEY, 107)]].concat()
        );
        for _ in 0..3 {
            camera.send(&mut window, false);
        }
        let group = [(KEY, 107), (DELTA, 108), (DELTA, 109), (DELTA, 110)];
        assert_eq!(read(&window, &mut slow), group);
        // A second viewer starts at once instead of waiting for a key picture.
        assert_eq!(
            read(&window, &mut Cursor::default()),
            [&[(FORMAT, 0)][..], &group].concat()
        );
        // Nobody opens with a picture from before a silence.
        tokio::time::advance(SILENCE).await;
        assert!(read(&window, &mut Cursor::default()).is_empty());
    }

    #[tokio::test(start_paused = true)]
    async fn a_lost_picture_or_restarted_camera_waits_for_a_key() {
        let mut window = Window::default();
        let mut camera = encoder(false, 5000);
        let mut viewer = Cursor::default();
        camera.send(&mut window, true);
        read(&window, &mut viewer);
        camera.count += 1;
        assert!(!camera.send(&mut window, false));
        assert!(!camera.send(&mut window, false));
        assert!(camera.send(&mut window, true));
        assert_eq!(read(&window, &mut viewer), [(KEY, 5004)]);
        let mut camera = encoder(false, 0);
        assert!(!camera.send(&mut window, false));
        assert!(camera.send(&mut window, true));
        assert_eq!(read(&window, &mut viewer), [(KEY, 2)]);
        // A picture that the decoder would refuse ends the group.
        let broken = RoadHeader {
            small: false,
            key: false,
            width: 64,
            height: 48,
            frame: 3,
            count: 3,
        };
        assert!(!window.receive(broken, &[], &[0, 0, 1]));
        camera.frame = 3;
        camera.count = 3;
        assert!(!camera.send(&mut window, false));
    }

    #[tokio::test(start_paused = true)]
    async fn the_small_stream_bridges_a_silence_and_time_never_runs_back() {
        let mut window = Window::default();
        let mut vision = encoder(false, 0);
        let mut small = encoder(true, 0);
        let mut viewer = Cursor::default();
        vision.send(&mut window, true);
        assert!(!small.send(&mut window, true));
        assert_eq!(read(&window, &mut viewer), [(FORMAT, 0), (KEY, 1)]);
        tokio::time::advance(SILENCE).await;
        small.frame = 40;
        assert!(small.send(&mut window, true));
        assert!(small.send(&mut window, false));
        let bridged = [(FORMAT, 0), (KEY, 41), (DELTA, 42)];
        assert_eq!(read(&window, &mut viewer), bridged);
        // The restarted encoder is a little behind the small stream at first.
        vision.frame = 40;
        assert!(!vision.send(&mut window, true));
        assert!(!vision.send(&mut window, false));
        assert!(!small.send(&mut window, false));
        assert!(!vision.send(&mut window, false));
        assert!(vision.send(&mut window, true));
        assert_eq!(read(&window, &mut viewer), [(FORMAT, 0), (KEY, 44)]);
    }

    #[tokio::test(start_paused = true)]
    async fn memory_stays_bounded_without_key_pictures() {
        let mut window = Window::default();
        let mut camera = encoder(false, 0);
        camera.send(&mut window, true);
        for _ in 0..2 * MAX_PICTURES {
            camera.send(&mut window, false);
            assert!(window.pictures.len() <= MAX_PICTURES);
        }
        assert!(window.pictures.is_empty() && window.bytes == 0);
        tokio::time::advance(Duration::from_millis(50)).await;
        assert!(camera.send(&mut window, true));
        for _ in 0..3 {
            camera.send(&mut window, true);
        }
        let bytes: usize = window.pictures.iter().map(|p| p.message.len()).sum();
        assert_eq!((window.pictures.len(), window.bytes), (2, bytes));
    }
}
