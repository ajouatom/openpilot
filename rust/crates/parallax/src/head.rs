//! rev425/heads/v4.py V4.2.25 as Carrot runs it: no map, no cabin camera and
//! no answer of the newest slot's side net, which leaves out the side view
//! altogether. The motion mask is all zero, so that branch is constant.
//! Missing or masked audio contributes exactly zero.
use crate::{
    cells::{PastFrame, PastTable, CELLS, COMPONENTS, SPATIAL, WIDTH},
    math::{add_scaled, dot, softmax, Error, Linear, Norm, Weights},
};

pub const SLOTS: usize = 8;
pub const PAST: usize = 16;
pub const PAST_STRIDE: u64 = 2;
pub const LAMPS: usize = 165;
pub const MEMORY: usize = 6;
pub const MEMORY_WIDTH: usize = 72;
const GLIMPSES: usize = 8;
const LOOKS: usize = 4;
const SALIENCY: usize = 4;
/// Cells of one slot in `read_where`: the camera's, then the unused views'.
const PLACES: usize = 343;
/// Peaks of the camera's cells, then of the unused views' (left at zero).
const PEAKS: usize = 5;
const ROOT: usize = 96;
const SIGNAL: usize = 16;
const SCALE: [f32; 6] = [1., 5., 1., 2., 2., 10.];
pub const HORIZONS: usize = 10;

/// One moment of the drive, as `context::Context` builds it.
pub struct Observation<'a> {
    /// Lamp rows now and 0.5, 1 and 1.5 s back.
    pub lamps: &'a [f32],
    pub summary: &'a [f32],
    /// The normalised camera grid, `[32, 512]`.
    pub grid: &'a [f32],
    pub memory: &'a [f32],
    pub memory_valid: [bool; MEMORY],
    /// `[8, 128, 36]`.
    pub cells: &'a [f32],
    pub slot_valid: [bool; SLOTS],
    pub past: [Option<&'a PastFrame>; PAST],
}

#[derive(Clone, Debug, PartialEq)]
pub struct Output {
    /// Acceleration (m/s²), yaw rate (°/s), 2 x curvature (°/m), side (m),
    /// speed change (m/s), heading change (°).
    pub values: [f32; 6],
    /// At `HORIZONS` times: time (s), forward (m), right (m), speed (m/s),
    /// acceleration (m/s²), heading right (°). The first forward value is the
    /// speed the head sees now; `plan` moves the speeds to the measured one
    /// and drives them along the headings.
    plan: [[f32; 6]; HORIZONS],
    /// Left and right blinker on, now and 2, 4 ... 10 s ahead.
    pub blinkers: [[f32; 2]; 6],
    pub scene: Option<Scene>,
}

/// V4 scene coordinates are only for rendering. Lead velocity is relative
/// to ego until publication, just like the plan's velocity.
#[derive(Clone, Debug, PartialEq)]
pub struct Scene {
    pub lane: [f32; 60],
    pub probability: [f32; 4],
    pub leads: [[f32; 25]; 3],
}
impl Output {
    #[must_use]
    pub fn plan(&self, speed: f32) -> [[f32; 6]; HORIZONS] {
        let shift = f64::from(speed) - f64::from(self.plan[0][1]);
        let (mut time, mut before, mut heading, mut forward) = (0., f64::from(speed), 0., 0.);
        self.plan.map(|[t, _, y, v, a, turned]| {
            let (now, next) = (f64::from(v) + shift, f64::from(turned).to_radians());
            // `distance_driven`: eight steps between two points.
            let mean = (0..8)
                .map(|step| {
                    let u = (f64::from(step) + 0.5) / 8.;
                    (before + (now - before) * u) * (heading + (next - heading) * u).cos()
                })
                .sum::<f64>()
                / 8.;
            forward += mean * (f64::from(t) - time);
            (time, before, heading) = (f64::from(t), now, next);
            [t, forward as f32, y, now as f32, a, turned]
        })
    }
}

/// An output branch: norm, SiLU layer, linear layer.
struct Branch(Norm, Linear, Linear);
impl Branch {
    fn load(w: &Weights, name: &str) -> Result<Self, Error> {
        Ok(Self(
            w.norm(&format!("{name}.0"))?,
            w.linear(&format!("{name}.1"))?,
            w.linear(&format!("{name}.3"))?,
        ))
    }
    fn apply(&self, x: &[f32]) -> Vec<f32> {
        self.2.apply(&self.1.silu(&self.0.apply(x)))
    }
}

/// `_recent`: the newest of four rows, and attention from it to all four.
struct Recent {
    embed: Linear,
    position: Vec<f32>,
    norm: Norm,
    qkv: Linear,
    mix: Linear,
    heads: usize,
}
impl Recent {
    fn load(w: &Weights, name: &str, heads: usize) -> Result<Self, Error> {
        Ok(Self {
            embed: w.linear(&format!("{name}.embed"))?,
            position: w.values(&format!("{name}.position"))?,
            norm: w.norm(&format!("{name}.norm"))?,
            qkv: w.linear(&format!("{name}.qkv"))?,
            mix: w.linear(&format!("{name}.mix"))?,
            heads,
        })
    }
    fn apply(&self, rows: &[f32]) -> Vec<f32> {
        let mut z = self.embed.apply(rows);
        z.iter_mut().zip(&self.position).for_each(|(z, p)| *z += p);
        let width = self.embed.out;
        let qkv = self.qkv.apply(&self.norm.apply(&z));
        let size = width / self.heads;
        let mut prior = vec![0.; width];
        for (head, prior) in prior.chunks_exact_mut(size).enumerate() {
            let part = |row: usize, which: usize| {
                &qkv[row * 3 * width + which * width + head * size..][..size]
            };
            let mut score: [f32; 4] =
                std::array::from_fn(|row| dot(part(0, 0), part(row, 1)) / (size as f32).sqrt());
            softmax(&mut score);
            for (row, score) in score.into_iter().enumerate() {
                add_scaled(prior, score, part(row, 2));
            }
        }
        let mut out = z[..width].to_vec();
        add_scaled(&mut out, 1., &self.mix.apply(&prior));
        out
    }
}

pub struct Head {
    audio: crate::audio::Reader,
    motion: Vec<f32>,
    signal: Recent,
    summary: Linear,
    request: (Norm, Linear),
    content: Linear,
    position: Linear,
    spatial: Linear,
    gridout: Linear,
    memory: [Linear; 3],
    read_score: Linear,
    read_where: Vec<f32>,
    read_out: (Norm, Linear),
    intent: [Linear; 2],
    branch: [[Linear; 3]; 2],
    query: (Norm, Linear),
    path: Linear,
    look: Linear,
    mix: Linear,
    plan: Branch,
    /// Acceleration and yaw rate, read from the plan.
    request_path: Linear,
    blinkers: Branch,
    lane: Branch,
    lead: Branch,
    lane_mean: [f32; 60],
    lane_std: [f32; 60],
    plan_mean: Vec<f32>,
    plan_std: Vec<f32>,
    horizons: [f32; HORIZONS],
    past: PastTable,
}

impl Head {
    pub fn load(w: &Weights) -> Result<Self, Error> {
        if w.fixed::<6>("scale")? != SCALE
            || w.values("ctx.past_count")? != [PAST as f32]
            || w.values("ctx.past_stride")? != [PAST_STRIDE as f32]
            || w.values("plan_own_speed")?.is_empty()
            || w.values("read_where")?.len() != SALIENCY * SLOTS * PLACES
        {
            return Err(Error("weights are of another head"));
        }
        let branch = |i| -> Result<[Linear; 3], Error> {
            Ok([
                w.linear(&format!("branch.{i}.0"))?,
                w.linear(&format!("branch.{i}.2"))?,
                w.linear(&format!("read.{i}"))?,
            ])
        };
        Ok(Self {
            audio: crate::audio::Reader::load(w)?,
            motion: Recent::load(w, "motion", 3)?.apply(&[0.; 4 * 40]),
            signal: Recent::load(w, "signal", 2)?,
            summary: w.linear("summary.1")?,
            request: (w.norm("request.0")?, w.linear("request.1")?),
            content: w.linear("content")?,
            position: w.linear("position")?,
            spatial: w.linear("spatial.1")?,
            gridout: w.linear("gridout")?,
            memory: [
                w.linear("memoryk")?,
                w.linear("memoryv")?,
                w.linear("memoryout")?,
            ],
            read_score: w.linear("read_score")?,
            read_where: w.values("read_where")?,
            read_out: (w.norm("read_out.0")?, w.linear("read_out.2")?),
            intent: [w.linear("intent.0")?, w.linear("intent.2")?],
            branch: [branch(0)?, branch(1)?],
            query: (w.norm("query.0")?, w.linear("query.1")?),
            path: w.linear("path")?,
            look: w.linear("look")?,
            mix: w.linear("mix.1")?,
            plan: Branch::load(w, "plan_head")?,
            request_path: w.linear("request_path")?,
            blinkers: Branch::load(w, "blink_head")?,
            lane: Branch::load(w, "lane_head")?,
            lead: Branch::load(w, "lead_head")?,
            lane_mean: w.fixed("lane_mean")?,
            lane_std: w.fixed("lane_std")?,
            plan_mean: w.values("plan_mean")?,
            plan_std: w.values("plan_std")?,
            horizons: w.fixed("plan_horizons")?,
            past: PastTable::load(w)?,
        })
    }
    #[must_use]
    pub fn past(&self) -> &PastTable {
        &self.past
    }
    /// The newest and past grids, read with the request `ask`.
    fn glimpse(&self, ask: &[f32], input: &Observation) -> Vec<f32> {
        let content = self.content.apply(ask);
        let position = self.position.apply(ask);
        let mut read = Vec::with_capacity(GLIMPSES * SPATIAL);
        for (g, content) in content.chunks_exact(512).enumerate() {
            let position = &position[g * 32 * (1 + PAST)..][..32 * (1 + PAST)];
            let scale = 1. / 512f32.sqrt();
            let mut score = [f32::NEG_INFINITY; 32 * (1 + PAST)];
            for (score, grid) in score.iter_mut().zip(input.grid.chunks_exact(512)) {
                *score = dot(content, grid) * scale;
            }
            let components: Vec<f32> = self
                .past
                .back
                .chunks_exact(512)
                .map(|row| dot(content, row))
                .collect();
            let offset = dot(content, &self.past.offset);
            for (score, past) in score[32..].chunks_exact_mut(32).zip(&input.past) {
                let Some(past) = past else { continue };
                for (score, token) in score.iter_mut().zip(past.tokens.chunks_exact(COMPONENTS)) {
                    *score = (dot(&components, token) + offset) * scale;
                }
            }
            score.iter_mut().zip(position).for_each(|(s, p)| *s += p);
            softmax(&mut score);
            let mut newest = [0.; 512];
            for (score, grid) in score.iter().zip(input.grid.chunks_exact(512)) {
                add_scaled(&mut newest, *score, grid);
            }
            let mut spatial = self.spatial.apply(&newest);
            for (score, past) in score[32..].chunks_exact(32).zip(&input.past) {
                let Some(past) = past else { continue };
                for (score, values) in score.iter().zip(past.spatial.chunks_exact(SPATIAL)) {
                    add_scaled(&mut spatial, *score, values);
                }
            }
            read.extend(spatial);
        }
        self.gridout.apply(&read)
    }

    fn remember(&self, ask: &[f32], input: &Observation) -> Vec<f32> {
        let [key, value, out] = &self.memory;
        let keys = key.apply(input.memory);
        let values = value.apply(input.memory);
        // The last entry is a null memory of score and value zero.
        let mut score = [0.; MEMORY + 1];
        for (i, (score, key)) in score.iter_mut().zip(keys.chunks_exact(key.out)).enumerate() {
            *score = if input.memory_valid[i] {
                dot(ask, key) / (key.len() as f32).sqrt()
            } else {
                f32::NEG_INFINITY
            };
        }
        softmax(&mut score);
        let mut read = vec![0.; value.out];
        for (score, value) in score.iter().zip(values.chunks_exact(value.out)) {
            add_scaled(&mut read, *score, value);
        }
        out.apply(&read)
    }

    fn decode(&self, root: &[f32], signal: &[f32]) -> (Vec<f32>, [f32; 6]) {
        let pair = [root, signal].concat();
        let mut intent = self.intent[1].apply(&self.intent[0].silu(&pair));
        add_scaled(&mut intent, 1., signal);
        let features = [root, &intent[..]].concat();
        let mut out = [0.; 6];
        for (out, [first, second, read]) in out.chunks_exact_mut(3).zip(&self.branch) {
            let mut branch = second.apply(&first.silu(&features));
            add_scaled(&mut branch, 1., root);
            out.copy_from_slice(&read.apply(&branch));
        }
        (features, out)
    }

    /// `content_read`: the strongest cells, so one car is not averaged away.
    fn strongest(&self, input: &Observation) -> Vec<f32> {
        let cells = input.cells;
        let mut x = vec![0.; (SALIENCY + PEAKS) * WIDTH];
        let scores = self.read_score.apply(cells);
        for (head, seen) in x[..SALIENCY * WIDTH].chunks_exact_mut(WIDTH).enumerate() {
            let mut score: Vec<f32> = (0..SLOTS * CELLS)
                .map(|cell| {
                    let slot = cell / CELLS;
                    if !input.slot_valid[slot] {
                        return f32::NEG_INFINITY;
                    }
                    let place = self.read_where[(head * SLOTS + slot) * PLACES + cell % CELLS];
                    (scores[cell * SALIENCY + head] + place) / 0.25
                })
                .collect();
            softmax(&mut score);
            for (score, cell) in score.iter().zip(cells.chunks_exact(WIDTH)) {
                add_scaled(seen, *score, cell);
            }
        }
        // The peak of each number over the newest two slots. The newest is
        // always there.
        let peak = &mut x[SALIENCY * WIDTH..][..WIDTH];
        peak.fill(f32::NEG_INFINITY);
        for slot in (0..2).filter(|slot| input.slot_valid[*slot]) {
            for cell in cells[slot * CELLS * WIDTH..][..CELLS * WIDTH].chunks_exact(WIDTH) {
                peak.iter_mut()
                    .zip(cell)
                    .for_each(|(peak, x)| *peak = peak.max(*x));
            }
        }
        self.read_out.1.apply(&self.read_out.0.apply(&x))
    }

    fn scene(&self, features: &[f32]) -> Option<Scene> {
        let lanes = self.lane.apply(features);
        let lead = self.lead.apply(features);
        let lane: [f32; 60] = std::array::from_fn(|i| {
            let v = lanes[i] * self.lane_std[i] + self.lane_mean[i];
            if (20..40).contains(&i) || i >= 50 {
                v.exp()
            } else {
                v
            }
        });
        let probability = std::array::from_fn(|i| crate::math::sigmoid(lanes[60 + i]));
        let leads: [[f32; 25]; 3] = std::array::from_fn(|i| {
            std::array::from_fn(|k| {
                let x = lead[i * 25 + k];
                if k == 0 {
                    crate::math::sigmoid(x)
                } else {
                    x * [50., 5., 10., 3.][(k - 1) % 4]
                }
            })
        });
        lane.iter()
            .chain(&probability)
            .chain(leads.iter().flatten())
            .all(|x| x.is_finite())
            .then_some(Scene {
                lane,
                probability,
                leads,
            })
    }

    pub fn predict(&self, input: &Observation) -> Result<Output, Error> {
        self.predict_with_audio(input, None)
    }
    pub fn predict_with_audio(
        &self,
        input: &Observation,
        audio: Option<&crate::audio::Features>,
    ) -> Result<Output, Error> {
        if input.lamps.len() != 4 * LAMPS
            || input.summary.len() != 64
            || input.grid.len() != 32 * 512
            || input.memory.len() != MEMORY * MEMORY_WIDTH
            || input.cells.len() != SLOTS * CELLS * WIDTH
            || !input.slot_valid[0]
        {
            return Err(Error("observation shape"));
        }
        let mut root = self.motion.clone();
        add_scaled(&mut root, 0.18, &self.summary.apply(input.summary));
        let signal = self.signal.apply(input.lamps);
        let request = [&root[..], &signal[..]].concat();
        let ask = self.request.1.silu(&self.request.0.apply(&request));
        add_scaled(&mut root, 0.12, &self.glimpse(&ask, input));
        add_scaled(&mut root, 0.10, &self.remember(&ask, input));
        if let Some(features) = audio {
            add_scaled(&mut root, 0.10, &self.audio.read(&ask, features));
        }
        let cells = input.cells;
        add_scaled(&mut root, 1., &self.strongest(input));
        debug_assert_eq!((root.len(), signal.len()), (ROOT, SIGNAL));
        let (mut features, mut out) = self.decode(&root, &signal);
        for _ in 0..2 {
            let mut query = self.query.1.silu(&self.query.0.apply(&features));
            add_scaled(&mut query, 1., &self.path.apply(&out));
            let rays = self.look.apply(&query);
            let mut view = vec![0.; LOOKS * WIDTH];
            for (ray, view) in rays.chunks_exact(WIDTH).zip(view.chunks_exact_mut(WIDTH)) {
                let mut score: Vec<f32> = cells
                    .chunks_exact(WIDTH)
                    .enumerate()
                    .map(|(at, cell)| {
                        if input.slot_valid[at / CELLS] {
                            dot(ray, cell) / 6.
                        } else {
                            f32::NEG_INFINITY
                        }
                    })
                    .collect();
                softmax(&mut score);
                for (score, cell) in score.iter().zip(cells.chunks_exact(WIDTH)) {
                    add_scaled(view, *score, cell);
                }
            }
            let mut looked = root.clone();
            add_scaled(&mut looked, 0.15, &self.mix.apply(&view));
            (features, out) = self.decode(&looked, &signal);
        }
        let plan = self.plan.apply(&features);
        out[..2].copy_from_slice(&self.request_path.apply(&plan));
        let blinkers = self.blinkers.apply(&features);
        let values: [f32; 6] = std::array::from_fn(|i| out[i] * SCALE[i]);
        if !values
            .iter()
            .chain(&plan)
            .chain(&blinkers)
            .all(|x| x.is_finite())
        {
            return Err(Error("nonfinite forecast"));
        }
        Ok(Output {
            scene: self.scene(&features),
            values,
            plan: std::array::from_fn(|t| {
                let [x, y, v, a, heading] = std::array::from_fn(|k| {
                    plan[t * 5 + k] * self.plan_std[t * 5 + k] + self.plan_mean[t * 5 + k]
                });
                [self.horizons[t], x, y, v, a, heading]
            }),
            blinkers: std::array::from_fn(|t| {
                std::array::from_fn(|side| crate::math::sigmoid(blinkers[t * 2 + side]))
            }),
        })
    }
}
