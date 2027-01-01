//! Native port of signal_tracker.SignalTracker. No scheduling or vehicle interfaces.
mod cv;
mod dim;
mod pixels;
mod proposals;
mod temporal;
mod transition;
use cv::Cv;
use std::ffi::{c_char, CString};
use std::fmt::Write;
use temporal::Tracker;

fn f(v: i32) -> f64 {
    v as f64
}
#[derive(Clone, Copy, Default, Debug)]
struct Rect {
    x: i32,
    y: i32,
    w: i32,
    h: i32,
}
impl Rect {
    fn new(x: i32, y: i32, w: i32, h: i32) -> Self {
        Self { x, y, w, h }
    }
    fn edges(x: i32, y: i32, x2: i32, y2: i32) -> Self {
        Self::new(x, y, x2 - x, y2 - y)
    }
    fn right(self) -> i32 {
        self.x + self.w
    }
    fn bottom(self) -> i32 {
        self.y + self.h
    }
    fn area(self) -> i32 {
        self.w * self.h
    }
    fn contains(self, x: i32, y: i32) -> bool {
        x >= self.x && x < self.right() && y >= self.y && y < self.bottom()
    }
    fn pad(self, p: i32, w: i32, h: i32) -> Self {
        Self::edges(
            (self.x - p).max(0),
            (self.y - p).max(0),
            (self.right() + p).min(w),
            (self.bottom() + p).min(h),
        )
    }
    fn overlap(self, b: Self) -> f64 {
        let a = self;
        let inter = (a.right().min(b.right()) - a.x.max(b.x)).max(0)
            * (a.bottom().min(b.bottom()) - a.y.max(b.y)).max(0);
        f(inter) / f((a.area() + b.area() - inter).max(1))
    }
    fn coords(self) -> impl Iterator<Item = (i32, i32)> {
        (self.y..self.bottom()).flat_map(move |y| (self.x..self.right()).map(move |x| (x, y)))
    }
}
#[derive(Debug, Copy, Clone, Default, PartialEq, Eq)]
enum Color {
    Red,
    Green,
    #[default]
    Unknown,
}
use Color::*;
impl Color {
    fn name(self) -> &'static str {
        match self {
            Red => "red",
            Green => "green",
            Unknown => "unknown",
        }
    }
    fn xc(self) -> f64 {
        if self == Red {
            0.125
        } else {
            0.875
        }
    }
}
#[derive(Default, Clone, Debug)]
struct Detection {
    rect: Rect,
    raw: Color,
    quality: f64,
    source: &'static str,
    peaks: [f64; 4],
    contrast: Option<f64>,
    diam: Option<i32>,
    score: Option<f64>,
    continuity: Option<u64>,
    motion: bool,
    rejected: Option<&'static str>,
}
impl Detection {
    fn write(&self, s: &mut String) {
        let b = self.rect;
        write!(
            s,
            r#"{{"box":[{},{},{},{}],"raw":"{}","quality":{:?},"source":"{}""#,
            b.x,
            b.y,
            b.right(),
            b.bottom(),
            self.raw.name(),
            self.quality,
            self.source
        )
        .unwrap();
        for (key, v) in [
            "red_score",
            "green_score",
            "left_brightness",
            "right_brightness",
        ]
        .into_iter()
        .zip(self.peaks)
        {
            write!(s, r#","{key}":{v:?}"#).unwrap();
        }
        if let Some(v) = self.contrast {
            write!(s, r#","contrast":{v:?}"#).unwrap()
        }
        if let Some(v) = self.diam {
            write!(s, r#","core_diameter":{v}"#).unwrap()
        }
        if let Some(v) = self.score {
            write!(s, r#","match_score":{v:?}"#).unwrap()
        }
        if let Some(v) = self.continuity {
            write!(s, r#","continuity_id":{v}"#).unwrap()
        }
        if self.motion {
            s.push_str(r#","red_motion_verified":true"#)
        }
        if let Some(v) = self.rejected {
            write!(s, r#","green_rejected":"{v}""#).unwrap()
        }
        s.push('}');
    }
}
#[derive(Clone, Copy)]
struct Config {
    day: bool,
    robust: bool,
    green_limit: i32,
    verified: bool,
    recover: bool,
    faster: bool,
    dim: bool,
}
struct Frame<'a> {
    cv: Cv,
    cfg: Config,
    rgb: &'a [u8],
    gray: Vec<u8>,
    w: i32,
    h: i32,
}
impl Frame<'_> {
    fn pixel(&self, x: i32, y: i32) -> [i32; 3] {
        let i = ((y * self.w + x) * 3) as usize;
        [
            self.rgb[i] as i32,
            self.rgb[i + 1] as i32,
            self.rgb[i + 2] as i32,
        ]
    }
    fn gray(&self, x: i32, y: i32) -> u8 {
        self.gray[(y * self.w + x) as usize]
    }
}
pub struct Handle {
    cfg: Config,
    tracker: Tracker,
    output: CString,
}
#[no_mangle]
pub extern "C" fn tracker_new(flags: u32) -> *mut Handle {
    // Temporal extensions require all three production checks.
    let verified_mode = flags & 0b1011 == 0b1011;
    let cfg = Config {
        day: flags & 1 != 0,
        robust: flags & 2 != 0,
        green_limit: if flags & 4 != 0 { 90 } else { 105 },
        verified: flags & 8 != 0,
        recover: verified_mode && flags & 16 != 0,
        faster: verified_mode && flags & 32 != 0,
        dim: verified_mode && flags & 64 != 0,
    };
    Box::into_raw(Box::new(Handle {
        cfg,
        tracker: Tracker::default(),
        output: CString::default(),
    }))
}
/// # Safety
/// Caller owns this live handle exclusively and must free it exactly once.
#[no_mangle]
pub unsafe extern "C" fn tracker_free(p: *mut Handle) {
    if !p.is_null() {
        drop(Box::from_raw(p))
    }
}
/// # Safety
/// The handle is exclusive. rgb points to len live bytes. cv must implement cv.rs
/// synchronously without retaining pointers. The returned string is valid until the next call.
#[no_mangle]
pub unsafe extern "C" fn tracker_process(
    p: *mut Handle,
    cv: cv::Callback,
    rgb: *const u8,
    len: usize,
    w: i32,
    h: i32,
    ts: f64,
    allow: i32,
) -> *const c_char {
    let fail = std::ptr::null();
    if p.is_null()
        || rgb.is_null()
        || !ts.is_finite()
        || !(32..=8192).contains(&w)
        || !(32..=8192).contains(&h)
        || len != (w * h * 3) as usize
    {
        return fail;
    }
    let s = &mut *p;
    let rgb = std::slice::from_raw_parts(rgb, len);
    let cv = Cv(cv);
    let rows = if s.tracker.tracks.is_empty() {
        ((f(h) * 0.60) as i32 + 33).min(h)
    } else {
        h
    };
    let Ok(gray) = cv.gray(rgb, w, rows) else {
        return fail;
    };
    let frame = Frame {
        cv,
        cfg: s.cfg,
        rgb,
        gray,
        w,
        h,
    };
    let Ok(output) = s.tracker.process(frame, ts, allow & 1 != 0, allow & 2 != 0) else {
        return fail;
    };
    s.output = CString::new(output).unwrap();
    s.output.as_ptr()
}
