//! context/v4.py `V4Context`: what the head remembers of the drive, one entry
//! per 20 Hz camera frame. `begin` needs only the car's state, so the head can
//! run while the peer runs the camera model; `finish` adds that model's row.
use crate::{
    cells::{Occupancy, PastFrame, Pose, Slot, CELLS, WIDTH},
    head::{Head, Observation, Output, LAMPS, MEMORY, MEMORY_WIDTH, PAST, PAST_STRIDE, SLOTS},
    math::{Error, Weights},
    side::{Encoder, STRIPS},
};
use std::{
    collections::{BTreeMap, VecDeque},
    sync::Arc,
};

const RATE: f64 = 20.;
/// Seconds of history kept.
const TTL: f64 = 300.;
const MEMORY_S: [f64; 3] = [3., 8., 20.];
const BACK_M: [f64; 3] = [15., 40., 80.];
const SLOT_S: [f64; 4] = [0.5, 1., 1.5, 3.];
const SLACK_M: f64 = 8.;
const LAMP_NEVER_S: f64 = 60.;
const LAMP_NEVER_M: f64 = 500.;
/// The camera grid the head reads is one frame old.
const SOURCE_LAG: u64 = 1;
const SIDE_PAST: u64 = 10;
/// Lamp rows the head reads: now and 0.5, 1 and 1.5 s back.
const LAMP_TICKS: usize = 31;
/// Rows of the camera model's output this context reads.
pub const HIDDEN: std::ops::Range<usize> = 2066..18450;
pub const EARLY: usize = 128 * 24;
pub const SUMMARY: usize = 512;

/// The car's state at one camera frame. Curvature is positive to the right.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Motion {
    pub speed: f64,
    pub curvature: f64,
    pub left_blinker: bool,
    pub right_blinker: bool,
    pub left_blindspot: bool,
    pub right_blindspot: bool,
    pub right_hand_drive: bool,
}
impl Motion {
    fn signals(&self) -> [bool; 4] {
        [
            self.left_blinker,
            self.right_blinker,
            self.left_blindspot,
            self.right_blindspot,
        ]
    }
}

/// `PoseBank` row, with what the frame gives a history slot.
struct Row {
    tick: u64,
    frame: u64,
    station: f64,
    pose: [f64; 3],
    slot: Option<Arc<Slot>>,
}
struct Memory {
    now: f64,
    station: f64,
    ready: bool,
    values: Vec<f32>,
}
/// `[tick, valid, pose]` of the eight history slots of one frame.
type Slots = [Option<(u64, Pose)>; SLOTS];
struct View {
    frame: u64,
    grid: Arc<Grid>,
    slots: Slots,
    real: bool,
}
struct Grid {
    /// Normalised for the head.
    head: Vec<f32>,
    summary: Vec<f32>,
}
#[derive(Clone, Copy)]
struct Lamp {
    last_s: f64,
    last_m: f64,
    since: Option<f64>,
    lasted: f64,
}
struct LampRow {
    frame: u64,
    station: f64,
    on: [bool; 4],
}

pub struct Forecast {
    pub output: Output,
    pub source_frame: u64,
}

pub struct Context {
    pub audio: Option<crate::audio::Features>,
    head: Head,
    occupancy: Occupancy,
    encoder: Encoder,
    grid_mean: Vec<f32>,
    grid_std: Vec<f32>,
    mean: Vec<f32>,
    std: Vec<f32>,
    project: Vec<f32>,
    state: State,
}
#[derive(Default)]
struct State {
    last: Option<(u64, u64)>,
    tick: u64,
    started: bool,
    distance: f64,
    station: f64,
    memory: VecDeque<Memory>,
    rows: VecDeque<Row>,
    speed: f64,
    yaw_rate: f64,
    views: VecDeque<View>,
    pending: Option<(u64, Slots)>,
    motion: Motion,
    /// Frames observed since the start, up to LAMP_TICKS.
    warm: usize,
    /// Side, seconds and metres of the present signal, newest last.
    lamps: VecDeque<[f32; 5]>,
    side: i8,
    side_ticks: u32,
    side_distance: f64,
    lamp_speed: f64,
    signals: Option<[Lamp; 4]>,
    lamp_rows: VecDeque<LampRow>,
    lamp_s: f64,
    lamp_m: f64,
    past: BTreeMap<u64, PastFrame>,
    strips: BTreeMap<u64, Vec<u8>>,
    /// The side view of each frame as the head's cells.
    tokens: BTreeMap<u64, Arc<Vec<f32>>>,
}

impl Context {
    pub fn new() -> Result<Self, Error> {
        let w = Weights::embedded()?;
        Ok(Self {
            head: Head::load(&w)?,
            audio: None,
            occupancy: Occupancy::load(&w)?,
            encoder: Encoder::load(&w)?,
            grid_mean: w.values("ctx.grid_mean")?,
            grid_std: w.values("ctx.grid_std")?,
            mean: w.values("ctx.mean")?,
            std: w.values("ctx.std")?,
            project: w.values("ctx.proj")?,
            state: State::default(),
        })
    }
    pub fn reset(&mut self) {
        self.state = State::default();
    }

    /// This frame's side strips; the frame before it is encoded now, as it is
    /// the one the next forecast reads.
    pub fn add_strips(&mut self, frame: u64, strips: Vec<u8>) {
        if strips.len() != STRIPS {
            return;
        }
        let state = &mut self.state;
        state.strips.insert(frame, strips);
        state.strips = state.strips.split_off(&frame.saturating_sub(24));
        let Some(source) = frame.checked_sub(SOURCE_LAG) else {
            return;
        };
        let Some(now) = state.strips.get(&source) else {
            return;
        };
        let before = source
            .checked_sub(SIDE_PAST)
            .and_then(|f| state.strips.get(&f))
            .unwrap_or(now);
        let tokens = self.encoder.tokens(now, before);
        state
            .tokens
            .insert(source, Arc::new(self.head.side_cells(&tokens)));
        let oldest = state.rows.front().map_or(frame, |row| row.frame);
        state.tokens = state.tokens.split_off(&oldest.saturating_sub(24));
    }

    /// Starts one camera frame: the forecast when it is `wanted`, or None
    /// until 31 frames and 1.5 s of history are there. `finish` or
    /// `finish_missing` must follow.
    pub fn begin(
        &mut self,
        frame: u64,
        timestamp: u64,
        motion: Motion,
        wanted: bool,
    ) -> Result<Option<Forecast>, Error> {
        if !motion.speed.is_finite() || motion.speed < 0. || !motion.curvature.is_finite() {
            self.reset();
            return Err(Error("speed or curvature"));
        }
        if self.state.pending.is_some() {
            self.finish_missing();
        }
        if let Some((last, stamp)) = self.state.last {
            let bridge = if self.state.views.is_empty() { 0 } else { 1 };
            let step = frame.wrapping_sub(last);
            let elapsed = timestamp.saturating_sub(stamp);
            if frame <= last
                || step > bridge + 1
                || !(35_000_000 * step..=65_000_000 * step).contains(&elapsed)
            {
                self.reset();
            } else if step == 2 {
                // One skipped frame holds the last one's state, so every
                // history stays on the camera's own frame count.
                let held = self.state.motion;
                self.advance(last + 1, stamp + elapsed / 2, held);
                self.finish_missing();
                self.state.observe(last + 1, held);
            }
        }
        self.advance(frame, timestamp, motion);
        self.state.observe(frame, motion);
        self.state.motion = motion;
        if !wanted || self.state.warm < LAMP_TICKS {
            return Ok(None);
        }
        self.forecast(motion).map(Some)
    }

    /// The frame `begin` started, while its camera row is still to come.
    #[must_use]
    pub fn pending(&self) -> Option<u64> {
        self.state.pending.as_ref().map(|(frame, _)| *frame)
    }

    /// The camera model's row of the frame `begin` started: its hidden state,
    /// then the `parallax_vision` slice (early cells and summary).
    pub fn finish(&mut self, hidden: &[f32], vision: &[f32]) -> Result<(), Error> {
        let Some((frame, slots)) = self.state.pending.take() else {
            return Err(Error("a camera row without its frame"));
        };
        let size = EARLY + SUMMARY;
        if hidden.len() != HIDDEN.len()
            || vision.len() < size
            || !hidden.iter().chain(vision).all(|x| x.is_finite())
        {
            self.reset();
            return Err(Error("camera row"));
        }
        let early = &vision[vision.len() - size..][..EARLY];
        let mut average = vec![0f32; 512];
        hidden
            .chunks_exact(512)
            .for_each(|row| crate::math::add_scaled(&mut average, 1. / 32., row));
        let normal: Vec<f32> = average
            .iter()
            .zip(self.mean.iter().zip(&self.std))
            .map(|(x, (m, s))| ((x - m) / s).clamp(-6., 6.))
            .collect();
        let mut summary = vec![0.; 64];
        crate::math::row_times(&normal, &self.project, &mut summary);
        summary.iter_mut().for_each(|x| *x = x.clamp(-6., 6.));
        let grid = Arc::new(Grid {
            head: hidden
                .chunks_exact(512)
                .flat_map(|row| row.iter().zip(self.grid_mean.iter().zip(&self.grid_std)))
                .map(|(x, (m, s))| (x - m) / s)
                .collect(),
            summary,
        });
        let slot = Arc::new(self.occupancy.slot(early, hidden));
        self.state
            .past
            .insert(frame, self.head.past().frame(hidden));
        let oldest = frame.saturating_sub(4 * PAST_STRIDE * PAST as u64 + 8);
        self.state.past = self.state.past.split_off(&oldest);
        self.state.store(
            View {
                frame,
                grid,
                slots,
                real: true,
            },
            slot,
        );
        Ok(())
    }

    /// The frame `begin` started has no camera row: it holds the last one and
    /// is never read as a new frame.
    pub fn finish_missing(&mut self) {
        let Some((frame, slots)) = self.state.pending.take() else {
            return;
        };
        let grid = self.state.views.back().map(|view| view.grid.clone());
        let slot = self
            .state
            .rows
            .iter()
            .rev()
            .find_map(|row| row.slot.clone());
        match grid.zip(slot) {
            Some((grid, slot)) => self.state.store(
                View {
                    frame,
                    grid,
                    slots,
                    real: false,
                },
                slot,
            ),
            None => self.reset(),
        }
    }

    fn advance(&mut self, frame: u64, timestamp: u64, motion: Motion) {
        let slots = self.state.advance(frame, motion);
        self.state.last = Some((frame, timestamp));
        self.state.pending = Some((frame, slots));
    }

    fn forecast(&self, motion: Motion) -> Result<Forecast, Error> {
        let state = &self.state;
        // The previous frame's grid, or the real one before a skipped frame.
        let mut views = state.views.iter().rev();
        let newest = views.next().ok_or(Error("no camera frame yet"))?;
        let source = if newest.real {
            newest
        } else {
            views.next().filter(|v| v.real).unwrap_or(newest)
        };
        let mut cells = vec![0.; SLOTS * CELLS * WIDTH];
        let mut slot_valid = [false; SLOTS];
        let mut poses = [[0.; 4]; SLOTS];
        let mut side: [Option<Arc<Vec<f32>>>; SLOTS] = Default::default();
        // A slot without a frame is masked: its contents are never read.
        for (index, (slot, cells)) in source
            .slots
            .iter()
            .zip(cells.chunks_exact_mut(CELLS * WIDTH))
            .enumerate()
        {
            let Some((tick, pose)) = slot else { continue };
            let Some(row) = state.row(*tick) else {
                continue;
            };
            let Some(stored) = &row.slot else { continue };
            self.occupancy.cells(stored, *pose, cells);
            slot_valid[index] = true;
            poses[index] = *pose;
            side[index] = (0..=4)
                .filter_map(|back| row.frame.checked_sub(back))
                .find_map(|frame| state.tokens.get(&frame).cloned());
        }
        let (memory, memory_valid) = state.memories();
        let past = std::array::from_fn(|k| {
            source
                .frame
                .checked_sub(4 * PAST_STRIDE * (k as u64 + 1))
                .and_then(|frame| state.past.get(&frame))
        });
        let output = self.head.predict_with_audio(
            &Observation {
                lamps: &state.lamp_inputs(motion.right_hand_drive),
                summary: &source.grid.summary,
                grid: &source.grid.head,
                memory: &memory,
                memory_valid,
                cells: &cells,
                slot_valid,
                side,
                poses,
                past,
            },
            self.audio.as_ref(),
        )?;
        Ok(Forecast {
            output,
            source_frame: source.frame,
        })
    }
}

/// The last index whose value is at most `bound`, for values in order.
fn last_at_most<T>(rows: &VecDeque<T>, bound: f64, value: impl Fn(&T) -> f64) -> Option<usize> {
    rows.partition_point(|row| value(row) <= bound)
        .checked_sub(1)
}

impl State {
    fn seconds(tick: u64) -> f64 {
        tick as f64 / RATE
    }
    fn row(&self, tick: u64) -> Option<&Row> {
        let at = self.rows.partition_point(|row| row.tick < tick);
        self.rows.get(at).filter(|row| row.tick == tick)
    }

    /// `History.advance` and `PoseBank.step`.
    fn advance(&mut self, frame: u64, motion: Motion) -> Slots {
        let (speed, yaw_rate) = (motion.speed.max(0.), motion.speed * motion.curvature);
        self.tick = if self.started { self.tick + 1 } else { 0 };
        let now = Self::seconds(self.tick);
        self.station = self.distance;
        self.distance += motion.speed.clamp(0., 45.) * 0.05;
        while self.memory.front().is_some_and(|row| {
            let (age, back) = (now - row.now, self.station - row.station);
            age > MEMORY_S[2] + 0.215 && (age > TTL || back > BACK_M[2] + SLACK_M)
        }) {
            self.memory.pop_front();
        }
        let (station, pose) = match self.rows.back() {
            Some(last) if self.started => {
                let travel = 0.5 / RATE * (speed + self.speed);
                let turn = 0.5 / RATE * (yaw_rate + self.yaw_rate);
                let [x, y, angle] = last.pose;
                let (s, c) = (angle + 0.5 * turn).sin_cos();
                (
                    last.station + travel,
                    [x + travel * c, y + travel * s, angle + turn],
                )
            }
            _ => (0., [0.; 3]),
        };
        self.started = true;
        (self.speed, self.yaw_rate) = (speed, yaw_rate);
        self.rows.push_back(Row {
            tick: self.tick,
            frame,
            station,
            pose,
            slot: None,
        });
        self.prune();
        self.lookup()
    }

    /// Drops the frames no later look-back can reach: past 80 m plus its
    /// slack (and what one more frame drives, as the source is a frame old),
    /// or older than the history's life. While the car stands, only the
    /// newest of frames at one place can be read, four apart.
    fn prune(&mut self) {
        let Some(newest) = self.rows.back() else {
            return;
        };
        let (tick, station) = (newest.tick, newest.station);
        let recent = |row: &Row| Self::seconds(tick - row.tick) < SLOT_S[3] + 1.;
        while self.rows.front().is_some_and(|row| {
            !recent(row)
                && (station - row.station > BACK_M[2] + SLACK_M + 5.
                    || Self::seconds(tick - row.tick) > TTL + 1.)
        }) {
            self.rows.pop_front();
        }
        // The frame that just stopped being recent, if a later one replaces it.
        let limit = tick.saturating_sub((RATE * (SLOT_S[3] + 1.)) as u64);
        let at = self.rows.partition_point(|row| row.tick < limit);
        if let (Some(row), Some(later)) = (self.rows.get(at), self.rows.get(at + 4)) {
            if later.tick == row.tick + 4 && later.station == row.station {
                // A frame without its own side view reads the one before.
                if self.tokens.contains_key(&(row.frame + 1)) {
                    self.tokens.remove(&row.frame);
                }
                self.rows.remove(at);
            }
        }
    }

    /// `PoseBank.lookup`: now, four times back and three distances back.
    fn lookup(&self) -> Slots {
        let mut slots: Slots = [None; SLOTS];
        let Some(now) = self.rows.back() else {
            return slots;
        };
        slots[0] = Some((now.tick, [0.; 4]));
        // Frames of the training store are four apart.
        let find = |bound: f64, slack: f64, value: &dyn Fn(&Row) -> f64| -> Option<(u64, Pose)> {
            let mut at = last_at_most(&self.rows, bound + 1e-6, value)?;
            while !(now.tick - self.rows[at].tick).is_multiple_of(4) {
                at = at.checked_sub(1)?;
            }
            let row = &self.rows[at];
            let age = Self::seconds(now.tick) - Self::seconds(row.tick);
            if bound - value(row) > slack || age > TTL {
                return None;
            }
            let (dx, dy, turned) = (
                row.pose[0] - now.pose[0],
                row.pose[1] - now.pose[1],
                row.pose[2] - now.pose[2],
            );
            let (s, c) = now.pose[2].sin_cos();
            let pose = [
                dx * c + dy * s,
                dy * c - dx * s,
                turned.sin().atan2(turned.cos()),
                age,
            ];
            Some((row.tick, pose.map(|x| x as f32)))
        };
        for (slot, back) in slots[1..5].iter_mut().zip(SLOT_S) {
            *slot = find(Self::seconds(now.tick) - back, 0.62, &|row| {
                Self::seconds(row.tick)
            });
        }
        for (slot, back) in slots[5..].iter_mut().zip(BACK_M) {
            *slot = find(now.station - back, SLACK_M, &|row| row.station);
        }
        slots
    }

    /// `_advance_post`: the frame's camera data, and a memory row at 5 Hz.
    fn store(&mut self, view: View, slot: Arc<Slot>) {
        if view.frame % 4 == 2 {
            self.memory.push_back(Memory {
                now: Self::seconds(self.tick),
                station: self.station,
                ready: self.tick + 1 >= 136,
                values: view.grid.summary.clone(),
            });
        }
        if let Some(row) = self.rows.back_mut() {
            row.slot = Some(slot);
        }
        self.views.push_back(view);
        if self.views.len() > 2 {
            self.views.pop_front();
        }
    }

    /// `History.context`: summaries 3, 8 and 20 s and 15, 40 and 80 m back.
    fn memories(&self) -> (Vec<f32>, [bool; MEMORY]) {
        let mut values = vec![0.; MEMORY * MEMORY_WIDTH];
        let mut valid = [false; MEMORY];
        let now = Self::seconds(self.tick);
        let fresh = self.memory.back().is_some_and(|row| now - row.now <= 0.215);
        for (i, (out, valid)) in values
            .chunks_exact_mut(MEMORY_WIDTH)
            .zip(&mut valid)
            .enumerate()
        {
            let found = if i < 3 {
                last_at_most(&self.memory, now - MEMORY_S[i], |row| row.now)
            } else {
                last_at_most(&self.memory, self.station - BACK_M[i - 3], |row| {
                    row.station
                })
            };
            let Some(row) = found.map(|at| &self.memory[at]) else {
                continue;
            };
            let (age, back) = (now - row.now, self.station - row.station);
            *valid = fresh
                && row.ready
                && age >= 2.
                && if i < 3 {
                    age <= MEMORY_S[i] + 0.215
                } else {
                    age <= TTL && back <= BACK_M[i - 3] + SLACK_M
                };
            if *valid {
                out[..64].copy_from_slice(&row.values);
                out[64 + i] = 1.;
                out[70] = (age.ln_1p() / 3.) as f32;
                out[71] = (back.ln_1p() / 5.) as f32;
            }
        }
        (values, valid)
    }

    /// `_observe`: the signals of one frame.
    fn observe(&mut self, frame: u64, motion: Motion) {
        let speed = motion.speed.max(0.);
        self.lamp_s += 1. / RATE;
        self.lamp_m += speed / RATE;
        let on = motion.signals();
        let signals = self.signals.get_or_insert(
            [Lamp {
                last_s: f64::NEG_INFINITY,
                last_m: f64::NEG_INFINITY,
                since: None,
                lasted: 0.,
            }; 4],
        );
        for (lamp, on) in signals.iter_mut().zip(on) {
            if on {
                let since = *lamp.since.get_or_insert(self.lamp_s);
                (lamp.last_s, lamp.last_m, lamp.lasted) =
                    (self.lamp_s, self.lamp_m, self.lamp_s - since);
            } else {
                lamp.since = None;
            }
        }
        self.lamp_rows.push_back(LampRow {
            frame,
            station: self.lamp_m,
            on,
        });
        // Read: 20 s back, and 80 m back or else the oldest row held (300 s).
        if self.lamp_rows.len() > (TTL * RATE) as usize + 8 {
            self.lamp_rows.pop_front();
        }
        let side = i8::from(on[1]) - i8::from(on[0]);
        if side != 0 && side == self.side {
            self.side_ticks += 1;
            self.side_distance += (self.lamp_speed + speed) / (2. * RATE);
        } else {
            self.side_ticks = 0;
            self.side_distance = 0.;
        }
        (self.side, self.lamp_speed) = (side, speed);
        self.lamps.push_back([
            f32::from(u8::from(side < 0)),
            f32::from(u8::from(side > 0)),
            ((f64::from(self.side_ticks) / RATE).ln_1p() / 3.) as f32,
            (self.side_distance.ln_1p() / 5.) as f32,
            0.,
        ]);
        if self.lamps.len() > LAMP_TICKS {
            self.lamps.pop_front();
        }
        self.warm = self.lamps.len();
    }

    /// The lamp rows: the present signal at four moments, each with the same
    /// 80 numbers of blinker history and 80 of blind-spot history.
    fn lamp_inputs(&self, right_hand_drive: bool) -> Vec<f32> {
        let mut history = Vec::with_capacity(LAMPS - 5);
        let rows = &self.lamp_rows;
        let (Some(now), Some(signals)) = (rows.back(), &self.signals) else {
            return vec![0.; 4 * LAMPS];
        };
        let frames = (0..32).map(|k| 4 * k).chain([160, 400]);
        let mut at: Vec<usize> = frames
            .map(|back| rows.partition_point(|row| row.frame + back < now.frame))
            .collect();
        at.extend(BACK_M.map(|back| rows.partition_point(|row| row.station < now.station - back)));
        for pair in 0..2 {
            for row in &at {
                let row = &rows[(*row).min(rows.len() - 1)];
                history.extend(
                    row.on[2 * pair..2 * pair + 2]
                        .iter()
                        .map(|on| f32::from(u8::from(*on))),
                );
            }
            for lamp in &signals[2 * pair..2 * pair + 2] {
                history.extend([
                    (self.lamp_s - lamp.last_s).min(LAMP_NEVER_S).ln_1p() as f32,
                    (self.lamp_m - lamp.last_m).min(LAMP_NEVER_M).ln_1p() as f32,
                    lamp.lasted.ln_1p() as f32,
                ]);
            }
        }
        let mut out = Vec::with_capacity(4 * LAMPS);
        for tick in [30, 20, 10, 0] {
            let mut row = self.lamps[tick];
            row[4] = f32::from(u8::from(right_hand_drive));
            out.extend(row);
            out.extend(&history);
        }
        out
    }
}
