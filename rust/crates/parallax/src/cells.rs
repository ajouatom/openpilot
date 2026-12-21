//! heads/geometry.py: depth of the camera grid's cells, and one history
//! slot's 128 cells of 36 numbers in the pose of the current frame.
use crate::math::{dot, from_half, round_half, sigmoid, to_half, Error, Weights};

pub const CELLS: usize = 128;
pub const WIDTH: usize = 36;
/// Numbers of a cell that only its own frame decides.
const STATIC: usize = 28;

pub struct Occupancy {
    center: Vec<f32>,
    scale: Vec<f32>,
    w1: Vec<f32>,
    b1: Vec<f32>,
    position: Vec<f32>,
    w2: Vec<f32>,
    b2: Vec<f32>,
    bias: Vec<f32>,
    bins: Vec<f32>,
    mean: [f32; 4],
    std: [f32; 4],
    /// The V4 head's own normalisation of the same four columns.
    v4_mean: [f32; 4],
    v4_std: [f32; 4],
}

/// One frame's part of a slot: `[128, 28]` in binary16, and the cells' depth.
pub struct Slot {
    fixed: Vec<u16>,
    depth: [f32; CELLS],
}

/// Pose of a slot's frame in the current one: forward, right, yaw, age.
pub type Pose = [f32; 4];

fn x_of(cell: usize) -> f32 {
    ((cell % 16) as f32 * 32. + 15.5 - 256.) / 910.
}
fn y_of(cell: usize) -> f32 {
    ((cell / 16) as f32 * 32. + 15.5 - 47.6) / 910.
}

impl Occupancy {
    pub fn load(w: &Weights) -> Result<Self, Error> {
        let positive = |name| w.fixed::<4>(name).map(|v| v.map(|x| x.max(1e-6)));
        Ok(Self {
            center: w.values("occ.center")?,
            scale: w.values("occ.scale")?,
            w1: w.values("occ.w1")?,
            b1: w.values("occ.b1")?,
            position: w.values("occ.position")?,
            w2: w.values("occ.w2")?,
            b2: w.values("occ.b2")?,
            bias: w.values("occ.bias")?,
            bins: w.values("occ.bins")?,
            mean: w.fixed("occ.mean")?,
            std: positive("occ.std")?,
            v4_mean: w.fixed("ctx.mass_mean")?,
            v4_std: positive("ctx.mass_std")?,
        })
    }

    /// `from_grid`: inverse depth, two pixel displacements and near mass of
    /// each of the grid's 32 tokens.
    #[must_use]
    pub fn from_grid(&self, grid: &[f32]) -> [[f32; 4]; 32] {
        let hidden = self.b1.len();
        let outputs = self.b2.len();
        let bins = self.bins.len();
        let mut result = [[0.; 4]; 32];
        let (mut z, mut y) = (vec![0.; 512], vec![0.; hidden]);
        let mut raw = vec![0.; outputs];
        for (token, (grid, result)) in grid.chunks_exact(512).zip(&mut result).enumerate() {
            for (z, (x, (c, s))) in z
                .iter_mut()
                .zip(grid.iter().zip(self.center.iter().zip(&self.scale)))
            {
                *z = ((x - c) / s).clamp(-5., 5.);
            }
            crate::math::row_times(&z, &self.w1, &mut y);
            for (i, y) in y.iter_mut().enumerate() {
                *y += self.b1[i] + self.position[token * hidden + i];
                *y *= sigmoid(y.clamp(-80., 80.));
            }
            crate::math::row_times(&y, &self.w2, &mut raw);
            raw.iter_mut().zip(&self.b2).for_each(|(r, b)| *r += b);
            let mut probs: Vec<f32> = raw[..bins]
                .iter()
                .zip(&self.bias[token * bins..])
                .map(|(r, b)| r + b)
                .collect();
            crate::math::softmax(&mut probs);
            let near = probs
                .iter()
                .zip(&self.bins)
                .filter(|(_, bin)| **bin >= 1. / 15.)
                .map(|(p, _)| p)
                .sum();
            *result = [
                dot(&probs, &self.bins),
                2. * raw[bins].tanh(),
                2. * raw[bins + 1].tanh(),
                near,
            ];
        }
        result
    }

    /// `prepare_slot`: `early` is the camera trunk's `[128, 24]`.
    #[must_use]
    pub fn slot(&self, early: &[f32], grid: &[f32]) -> Slot {
        let tokens = self.from_grid(grid);
        let mut fixed = vec![0u16; CELLS * STATIC];
        let mut depth = [0.; CELLS];
        for (cell, out) in fixed.chunks_exact_mut(STATIC).enumerate() {
            // 4x8 tokens to 8x16 cells: half-pixel centres, edges repeated.
            let x = ((cell % 16) as f32 * 0.5 - 0.25).clamp(0., 7.);
            let y = ((cell / 16) as f32 * 0.5 - 0.25).clamp(0., 3.);
            let (left, top) = (x as usize, y as usize);
            let (right, bottom) = ((left + 1).min(7), (top + 1).min(3));
            let (dx, dy) = (x - left as f32, y - top as f32);
            let mass: [f32; 4] = std::array::from_fn(|k| {
                tokens[8 * top + left][k] * (1. - dy) * (1. - dx)
                    + tokens[8 * top + right][k] * (1. - dy) * dx
                    + tokens[8 * bottom + left][k] * dy * (1. - dx)
                    + tokens[8 * bottom + right][k] * dy * dx
            });
            depth[cell] = 1. / mass[0].clamp(1. / 120., 1. / 3.5);
            for (out, value) in out.iter_mut().zip(&early[cell * 24..cell * 24 + 24]) {
                *out = to_half(*value);
            }
            for k in 0..4 {
                out[24 + k] = to_half(((mass[k] - self.mean[k]) / self.std[k]).clamp(-6., 6.));
            }
        }
        Slot { fixed, depth }
    }

    /// `cells_from_slots` for one slot, with V4's mass normalisation.
    pub fn cells(&self, slot: &Slot, [dx, dy, yaw, age]: Pose, out: &mut [f32]) {
        let (s, c) = yaw.sin_cos();
        let elapsed = round_half(age.ln_1p() / 3.);
        for (cell, out) in out.chunks_exact_mut(WIDTH).take(CELLS).enumerate() {
            for (out, half) in out
                .iter_mut()
                .zip(&slot.fixed[cell * STATIC..(cell + 1) * STATIC])
            {
                *out = from_half(*half);
            }
            for k in 0..4 {
                let mass = out[24 + k] * self.std[k] + self.mean[k];
                out[24 + k] = ((mass - self.v4_mean[k]) / self.v4_std[k]).clamp(-6., 6.);
            }
            let (z, x, y) = (slot.depth[cell], x_of(cell), y_of(cell));
            let right = x * z;
            out[28] = round_half((z * c - right * s + dx) / 40.);
            out[29] = round_half((z * s + right * c + dy) / 15.);
            out[30] = round_half(y * z / 6.);
            out[31] = round_half(x * 3.5);
            out[32] = round_half((y - 0.09) * 7.);
            out[33] = elapsed;
            out[34] = round_half(s);
            out[35] = round_half(c - 1.);
        }
    }
}

/// `PastTable`: a grid as 128 principal components per token (binary16, as
/// the training store) and those tokens through the glimpse read's spatial
/// layer. The read is linear, so past grids are never rebuilt.
pub struct PastTable {
    mean: Vec<f32>,
    /// `[512, 128]`.
    project: Vec<f32>,
    /// `[128, 512]`: components to the normalised grid.
    pub back: Vec<f32>,
    /// The normalised grid of zero components.
    pub offset: Vec<f32>,
    back_spatial: Vec<f32>,
    offset_spatial: Vec<f32>,
}
pub const COMPONENTS: usize = 128;
pub const SPATIAL: usize = 32;
pub struct PastFrame {
    pub tokens: Vec<f32>,
    pub spatial: Vec<f32>,
}

impl PastTable {
    pub fn load(w: &Weights) -> Result<Self, Error> {
        let project = w.values("ctx.past_proj")?;
        let mean = w.values("ctx.past_mean")?;
        let (grid_mean, grid_std) = (w.values("ctx.grid_mean")?, w.values("ctx.grid_std")?);
        let spatial = w.values("spatial.1.weight")?; // [32, 512]
        let mut back = vec![0.; COMPONENTS * 512];
        for i in 0..512 {
            for k in 0..COMPONENTS {
                back[k * 512 + i] = project[i * COMPONENTS + k] / grid_std[i];
            }
        }
        let offset: Vec<f32> = (0..512)
            .map(|i| (mean[i] - grid_mean[i]) / grid_std[i])
            .collect();
        let through = |row: &[f32]| -> Vec<f32> {
            spatial
                .chunks_exact(512)
                .map(|weight| dot(row, weight))
                .collect()
        };
        Ok(Self {
            back_spatial: back.chunks_exact(512).flat_map(through).collect(),
            offset_spatial: through(&offset),
            mean,
            project,
            back,
            offset,
        })
    }
    #[must_use]
    pub fn frame(&self, grid: &[f32]) -> PastFrame {
        let mut tokens = vec![0.; 32 * COMPONENTS];
        let mut spatial = vec![0.; 32 * SPATIAL];
        let mut centred = [0.; 512];
        for ((grid, token), spatial) in grid
            .chunks_exact(512)
            .zip(tokens.chunks_exact_mut(COMPONENTS))
            .zip(spatial.chunks_exact_mut(SPATIAL))
        {
            for (c, (x, m)) in centred.iter_mut().zip(grid.iter().zip(&self.mean)) {
                *c = x - m;
            }
            crate::math::row_times(&centred, &self.project, token);
            token.iter_mut().for_each(|x| *x = round_half(*x));
            crate::math::row_times(token, &self.back_spatial, spatial);
            spatial
                .iter_mut()
                .zip(&self.offset_spatial)
                .for_each(|(s, o)| *s += o);
        }
        PastFrame { tokens, spatial }
    }
}
