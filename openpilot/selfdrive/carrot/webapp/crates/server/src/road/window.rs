//! The newest pictures and values, prepared once and shared by every viewer.
//!
//! A viewer is only a position in here. One that falls behind continues at a key
//! picture and meanwhile gets the newest values alone, so nobody's slow link costs
//! memory or anybody else's time, and the graphics keep moving.
use super::SILENCE;
use crate::fmp4::{Config, TIMESCALE, fragment, initialization};
use axum::body::Bytes;
use std::{collections::VecDeque, sync::Arc};
use tokio::time::Instant;
use wire::packet::Shot;

/// The camera's 20 pictures a second. A picture's place on the browser's timeline
/// is its number, so the browser reads the number back from the video time and a
/// new connection continues on the same timeline.
const PICTURE: u32 = TIMESCALE / 20;
/// The first byte of a message.
const FORMAT: u8 = 1;
const SCENE: u8 = 2;
const VALUES: u8 = 3;
/// Pictures a viewer may be behind. After that a key picture is better.
const LATE: u64 = 8;
/// A new key picture shows sooner than this many old ones.
const START: u64 = 6;
/// A number this much lower is a restarted camera, not a late picture.
const REWIND: u32 = 64;
const MAX_PICTURES: usize = 128;
const MAX_BYTES: usize = 4 * 1024 * 1024;

struct Format {
    serial: u64,
    source: (Vec<u8>, u16, u16),
    config: Config,
    message: Bytes,
}

struct Picture {
    key: bool,
    frame: u32,
    format: Arc<Format>,
    message: Bytes,
}

#[derive(Default)]
pub(super) struct Window {
    format: Option<Arc<Format>>,
    formats: u64,
    /// Every picture since the last key picture has arrived.
    whole: bool,
    pictures: VecDeque<Picture>,
    bytes: usize,
    /// Number of pictures ever added. Positions never repeat.
    end: u64,
    /// The newest values alone, also those of a picture.
    values: Option<(u32, Bytes)>,
    last: Option<u32>,
    /// Counts the starts of the camera. Numbers of different runs do not compare.
    run: u64,
    shown: Option<Instant>,
}

#[derive(Default)]
pub(super) struct Cursor {
    next: Option<u64>,
    format: u64,
    run: u64,
    frame: Option<u32>,
    /// Nothing continues from here without a new key picture.
    pub lost: bool,
    /// Pictures were left out, because the browser did not keep up.
    pub skipped: bool,
}

impl Cursor {
    fn is_past(&self, frame: u32) -> bool {
        self.frame.is_some_and(|last| frame <= last)
    }
}

impl Window {
    pub fn shown(&self) -> Option<Instant> {
        self.shown
    }

    /// The program restarted or stopped. Whatever comes next needs a key picture.
    pub fn interrupt(&mut self) {
        self.whole = false;
    }

    pub fn configure(&mut self, bytes: &[u8], width: u16, height: u16) {
        let same = self.format.as_ref().is_some_and(|format| {
            let (known, w, h) = &format.source;
            known == bytes && (*w, *h) == (width, height)
        });
        if !same {
            self.formats += 1;
            self.format = prepare(self.formats, bytes, width, height);
            self.interrupt();
        }
    }

    /// False for a picture that cannot be shown without a key picture first.
    pub fn picture(&mut self, shot: Shot, values: &[u8], unit: &[u8]) -> bool {
        self.whole |= shot.key;
        let Some(format) = self.format.clone().filter(|_| self.whole) else {
            self.values(shot, values);
            return false;
        };
        if !self.follow(shot.frame) {
            self.interrupt();
            return false;
        }
        if self.pictures.is_empty() && !shot.key {
            // The camera's numbers started again, and took the key picture along.
            self.interrupt();
            self.keep(shot, values);
            return false;
        }
        let head = [
            shot.frame.to_le_bytes(),
            (values.len() as u32).to_le_bytes(),
        ];
        let mut prefix = Vec::with_capacity(10 + values.len() + unit.len() + 256);
        prefix.push(SCENE);
        prefix.extend_from_slice(&head[0]);
        prefix.push(shot.flags());
        prefix.extend_from_slice(&head[1]);
        prefix.extend_from_slice(values);
        let time = u64::from(shot.frame) * u64::from(PICTURE);
        let picture = fragment(
            prefix,
            &format.config,
            shot.frame,
            time,
            PICTURE,
            unit,
            shot.key,
        );
        self.keep(shot, values);
        let Ok(message) = picture else {
            self.interrupt();
            return false;
        };
        if shot.key {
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
        self.shown = Some(Instant::now());
        self.pictures.push_back(Picture {
            key: shot.key,
            frame: shot.frame,
            format,
            message: message.into(),
        });
        true
    }

    pub fn values(&mut self, shot: Shot, values: &[u8]) {
        if self.follow(shot.frame) {
            self.keep(shot, values);
        }
    }

    /// Whether this number is new. A much lower one starts everything again.
    fn follow(&mut self, frame: u32) -> bool {
        match self.last {
            Some(last) if frame <= last && last - frame <= REWIND => return false,
            Some(last) if frame <= last => {
                self.clear();
                self.run += 1;
            }
            _ => (),
        }
        self.last = Some(frame);
        true
    }

    fn keep(&mut self, shot: Shot, values: &[u8]) {
        self.values = (!values.is_empty()).then(|| {
            let mut message = Vec::with_capacity(6 + values.len());
            message.push(VALUES);
            message.extend_from_slice(&shot.frame.to_le_bytes());
            message.push(shot.flags());
            message.extend_from_slice(values);
            (shot.frame, message.into())
        });
    }

    fn clear(&mut self) {
        self.pictures.clear();
        self.bytes = 0;
    }

    /// The newest group stays for viewers a few pictures behind the next one.
    fn keep_one_group(&mut self) {
        let start = self.pictures.iter().rposition(|p| p.key).unwrap_or(0);
        for picture in self.pictures.drain(..start) {
            self.bytes -= picture.message.len();
        }
    }

    /// `spare` allows values ahead of the picture that a lost viewer waits for.
    pub fn next(&self, cursor: &mut Cursor, spare: bool) -> Option<Bytes> {
        if cursor.run != self.run {
            cursor.run = self.run;
            cursor.frame = None;
            cursor.next = None;
        }
        cursor.lost = false;
        // Never open with a picture from before a silence.
        if self.shown.is_some_and(|at| at.elapsed() < SILENCE) {
            if let Some(picture) = self.place(cursor) {
                if picture.format.serial != cursor.format {
                    cursor.format = picture.format.serial;
                    return Some(picture.format.message.clone());
                }
                cursor.next = cursor.next.map(|at| at + 1);
                cursor.frame = Some(picture.frame);
                return Some(picture.message.clone());
            }
            cursor.lost = cursor.next.is_none();
        }
        let (frame, message) = self.values.as_ref()?;
        if cursor.is_past(*frame) || (cursor.lost && !spare) {
            return None;
        }
        cursor.frame = Some(*frame);
        Some(message.clone())
    }

    /// The picture that this viewer needs next, if it is here.
    fn place(&self, cursor: &mut Cursor) -> Option<&Picture> {
        let first = self.end - self.pictures.len() as u64;
        if let Some(at) = cursor.next {
            if at == self.end {
                return None;
            }
            if at >= first && self.end - at <= LATE {
                return self.pictures.get((at - first) as usize);
            }
            cursor.next = None;
            cursor.skipped = true;
        }
        let key = self.pictures.iter().rposition(|p| p.key)?;
        let picture = &self.pictures[key];
        let at = first + key as u64;
        // Values that went ahead belong to later pictures.
        if self.end - at > START || cursor.is_past(picture.frame) {
            return None;
        }
        cursor.next = Some(at);
        Some(picture)
    }
}

fn prepare(serial: u64, bytes: &[u8], width: u16, height: u16) -> Option<Arc<Format>> {
    let config = Config::camera(bytes, width, height)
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
    use crate::fmp4::samples::{CONFIG, DELTA, IDR};
    use std::time::Duration;

    struct Encoder(u32);

    impl Encoder {
        fn send(&mut self, window: &mut Window, key: bool) -> bool {
            self.0 += 1;
            let shot = Shot {
                frame: self.0,
                key,
                wide: false,
            };
            window.picture(shot, b"values", if key { IDR } else { DELTA })
        }
    }

    fn window() -> Window {
        let mut window = Window::default();
        window.configure(CONFIG, 64, 48);
        window
    }

    fn number(message: &[u8]) -> u32 {
        u32::from_le_bytes(message[1..5].try_into().unwrap())
    }

    /// The kind of every message that is ready, with the number of scenes.
    fn read(window: &Window, cursor: &mut Cursor) -> Vec<(u8, u32)> {
        std::iter::from_fn(|| window.next(cursor, true))
            .map(|message| match message[0] {
                FORMAT => (FORMAT, 0),
                kind => (kind, number(&message)),
            })
            .collect()
    }

    #[tokio::test(start_paused = true)]
    async fn a_scene_carries_its_values_and_everyone_starts_at_a_key_picture() {
        let mut window = window();
        let mut camera = Encoder(100);
        let mut viewer = Cursor::default();
        // Joined in the middle of a group: the graphics move already.
        assert!(!camera.send(&mut window, false));
        assert_eq!(read(&window, &mut viewer), [(VALUES, 101)]);
        assert!(camera.send(&mut window, true));
        assert_eq!(window.next(&mut viewer, true).unwrap()[0], FORMAT);
        let scene = window.next(&mut viewer, true).unwrap();
        assert_eq!(scene[..16], *b"\x02\x66\0\0\0\x01\x06\0\0\0values");
        assert_eq!(&scene[20..24], b"moof");
        assert!(camera.send(&mut window, false));
        assert_eq!(read(&window, &mut viewer), [(SCENE, 103)]);
        // A second viewer starts at once instead of waiting for a key picture.
        let both = [(FORMAT, 0), (SCENE, 102), (SCENE, 103)];
        assert_eq!(read(&window, &mut Cursor::default()), both);
        // Later in the group a new key picture is quicker.
        for _ in 0..START {
            camera.send(&mut window, false);
        }
        let mut late = Cursor::default();
        assert_eq!(read(&window, &mut late), [(VALUES, 109)]);
        assert!(late.lost && !late.skipped);
        camera.send(&mut window, true);
        assert_eq!(read(&window, &mut late), [(FORMAT, 0), (SCENE, 110)]);
        assert!(!late.lost);
        // Nobody opens with a picture from before a silence.
        tokio::time::advance(SILENCE).await;
        let kinds = read(&window, &mut Cursor::default());
        assert_eq!(kinds, [(VALUES, 110)]);
    }

    #[tokio::test(start_paused = true)]
    async fn a_lagging_viewer_gets_the_newest_values_until_the_next_key_picture() {
        let mut window = window();
        let mut camera = Encoder(0);
        let mut viewer = Cursor::default();
        camera.send(&mut window, true);
        read(&window, &mut viewer);
        for _ in 0..LATE {
            camera.send(&mut window, false);
        }
        // This far behind is still better read than skipped.
        assert_eq!(read(&window, &mut viewer).len(), LATE as usize);
        for _ in 0..=LATE {
            camera.send(&mut window, false);
        }
        assert!(window.next(&mut viewer, false).is_none());
        assert!(viewer.lost && viewer.skipped);
        assert_eq!(read(&window, &mut viewer), [(VALUES, 18)]);
        camera.send(&mut window, false);
        assert_eq!(read(&window, &mut viewer), [(VALUES, 19)]);
        camera.send(&mut window, true);
        camera.send(&mut window, false);
        assert_eq!(read(&window, &mut viewer), [(SCENE, 20), (SCENE, 21)]);
    }

    #[tokio::test(start_paused = true)]
    async fn values_go_on_without_a_camera_and_never_run_back() {
        let mut window = window();
        let mut camera = Encoder(5000);
        let mut viewer = Cursor::default();
        camera.send(&mut window, true);
        read(&window, &mut viewer);
        let mut alone = |window: &mut Window, frame| {
            let shot = Shot {
                frame,
                ..Shot::default()
            };
            window.values(shot, b"alone");
            read(window, &mut viewer)
        };
        assert_eq!(alone(&mut window, 5002), [(VALUES, 5002)]);
        assert_eq!(alone(&mut window, 5001), []);
        // A camera that starts again counts from the beginning.
        assert_eq!(alone(&mut window, 7), [(VALUES, 7)]);
        let mut camera = Encoder(7);
        assert!(!camera.send(&mut window, false));
        assert!(camera.send(&mut window, true));
        assert_eq!(read(&window, &mut viewer), [(SCENE, 9)]);
    }

    #[tokio::test(start_paused = true)]
    async fn a_new_program_or_a_damaged_picture_needs_a_key_picture() {
        let mut window = window();
        let mut camera = Encoder(0);
        let mut viewer = Cursor::default();
        camera.send(&mut window, true);
        window.interrupt();
        assert!(!camera.send(&mut window, false));
        assert!(camera.send(&mut window, true));
        read(&window, &mut viewer);
        let broken = Shot {
            frame: 4,
            ..Shot::default()
        };
        assert!(!window.picture(broken, b"", &[0, 0, 1]));
        camera.0 = 4;
        assert!(!camera.send(&mut window, false));
        // Another size of the picture is told before its first key picture.
        window.configure(CONFIG, 48, 64);
        assert!(!camera.send(&mut window, false));
        assert!(camera.send(&mut window, true));
        let messages = read(&window, &mut viewer);
        assert_eq!(messages[messages.len() - 2..], [(FORMAT, 0), (SCENE, 7)]);
    }

    #[tokio::test(start_paused = true)]
    async fn memory_stays_bounded_without_key_pictures() {
        let mut window = window();
        let mut camera = Encoder(0);
        camera.send(&mut window, true);
        for _ in 0..2 * MAX_PICTURES {
            camera.send(&mut window, false);
            assert!(window.pictures.len() <= MAX_PICTURES);
        }
        assert!(window.pictures.is_empty() && window.bytes == 0);
        tokio::time::advance(Duration::from_millis(50)).await;
        for _ in 0..4 {
            assert!(camera.send(&mut window, true));
        }
        let bytes: usize = window.pictures.iter().map(|p| p.message.len()).sum();
        assert_eq!((window.pictures.len(), window.bytes), (2, bytes));
    }
}
