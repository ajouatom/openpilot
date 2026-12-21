//! vision/side.py and heads/edge.py: two 80x80 strips of the wide camera,
//! 43 degrees left and right, and the small network that reads them.
use crate::math::{add_scaled, silu, Error, Weights};

pub const SIZE: usize = 80;
/// Two strips, left then right.
pub const STRIPS: usize = 2 * SIZE * SIZE;
pub const TOKENS: usize = 50;
pub const TOKEN_WIDTH: usize = 32;
pub const YAW_DEG: f64 = 43.;
pub const FOV_DEG: f64 = 30.;
const CENTRE_ROW: f64 = 48.;

type Matrix = [[f64; 3]; 3];
fn product(a: Matrix, b: Matrix) -> Matrix {
    std::array::from_fn(|i| std::array::from_fn(|j| (0..3).map(|k| a[i][k] * b[k][j]).sum()))
}
fn device_from_calib([roll, pitch, yaw]: [f64; 3]) -> Matrix {
    let ((sr, cr), (sp, cp), (sy, cy)) = (roll.sin_cos(), pitch.sin_cos(), yaw.sin_cos());
    [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]
}

/// The strips' sampling points for one calibration.
pub struct Sampler {
    rpy: Option<[f64; 3]>,
    focal: f64,
    centre: [f64; 2],
    /// Point of each strip pixel in the half-size image.
    points: Vec<[f64; 2]>,
    range: Vec<u8>,
}
impl Sampler {
    /// The wide camera's focal length and principal point, in pixels.
    #[must_use]
    pub fn new(focal: f64, centre: [f64; 2]) -> Self {
        // The training video's full-range luma, from the sum of 2x2 pixels.
        let range = (0..=1020)
            .map(|sum| {
                ((f64::from(sum) / 4. - 16.) * 255. / 219.)
                    .round_ties_even()
                    .clamp(0., 255.) as u8
            })
            .collect();
        Self {
            rpy: None,
            focal,
            centre,
            points: Vec::new(),
            range,
        }
    }
    pub fn calibrate(&mut self, rpy: [f64; 3]) {
        if self.rpy == Some(rpy) {
            return;
        }
        let f = self.focal * 0.5;
        let intrinsics = [
            [f, 0., self.centre[0] * 0.5],
            [0., f, self.centre[1] * 0.5],
            [0., 0., 1.],
        ];
        let view = [[0., 1., 0.], [0., 0., 1.], [1., 0., 0.]];
        let camera = product(product(intrinsics, view), device_from_calib(rpy));
        let strip_focal = SIZE as f64 / 2. / (FOV_DEG / 2.).to_radians().tan();
        self.points.clear();
        for side in [-1., 1.] {
            let (s, c) = (side * YAW_DEG).to_radians().sin_cos();
            let turned = product(camera, [[c, -s, 0.], [s, c, 0.], [0., 0., 1.]]);
            for v in 0..SIZE {
                for u in 0..SIZE {
                    let ray = [
                        1.,
                        (u as f64 - SIZE as f64 / 2.) / strip_focal,
                        (v as f64 - CENTRE_ROW) / strip_focal,
                    ];
                    let [x, y, z]: [f64; 3] =
                        std::array::from_fn(|i| (0..3).map(|k| turned[i][k] * ray[k]).sum());
                    self.points.push([x / z, y / z]);
                }
            }
        }
        self.rpy = Some(rpy);
    }
    /// The strips of one full-resolution luma plane; outside it is 0.
    #[must_use]
    pub fn extract(
        &self,
        luma: &[u8],
        stride: usize,
        width: usize,
        height: usize,
    ) -> Option<Vec<u8>> {
        if self.points.len() != STRIPS
            || stride < width
            || luma.len() < stride * (height.max(1) - 1) + width
        {
            return None;
        }
        let (half_width, half_height) = ((width / 2) as i64, (height / 2) as i64);
        let pixel = |x: i64, y: i64| -> f64 {
            if x < 0 || y < 0 || x >= half_width || y >= half_height {
                return 0.;
            }
            let at = 2 * y as usize * stride + 2 * x as usize;
            let sum = [at, at + 1, at + stride, at + stride + 1]
                .iter()
                .map(|&i| usize::from(luma[i]))
                .sum::<usize>();
            f64::from(self.range[sum])
        };
        Some(
            self.points
                .iter()
                .map(|&[x, y]| {
                    if !(x.abs() < 1e6 && y.abs() < 1e6) {
                        return 0;
                    }
                    let (x0, y0) = (x.floor(), y.floor());
                    let (fx, fy) = (x - x0, y - y0);
                    let (x0, y0) = (x0 as i64, y0 as i64);
                    (0.5 + pixel(x0, y0) * (1. - fx) * (1. - fy)
                        + pixel(x0 + 1, y0) * fx * (1. - fy)
                        + pixel(x0, y0 + 1) * (1. - fx) * fy
                        + pixel(x0 + 1, y0 + 1) * fx * fy) as u8
                })
                .collect(),
        )
    }
}

struct Conv {
    kernel: usize,
    stride: usize,
    pad: usize,
    input: usize,
    size: usize,
    outputs: usize,
    /// `[kernel * kernel * input, outputs]`.
    weight: Vec<f32>,
    bias: Vec<f32>,
}
impl Conv {
    fn load(
        w: &Weights,
        index: usize,
        stride: usize,
        pad: usize,
        size: usize,
    ) -> Result<Self, Error> {
        let name = format!("side_enc.body.{index}");
        let tensor = w.get(&format!("{name}.weight"))?;
        let [outputs, input, kernel, _] = tensor.shape[..] else {
            return Err(Error("side view weights"));
        };
        let mut weight = vec![0.; tensor.data.len()];
        for o in 0..outputs {
            for i in 0..input {
                for at in 0..kernel * kernel {
                    weight[(at * input + i) * outputs + o] =
                        tensor.data[(o * input + i) * kernel * kernel + at];
                }
            }
        }
        Ok(Self {
            kernel,
            stride,
            pad,
            input,
            size,
            outputs,
            weight,
            bias: w.values(&format!("{name}.bias"))?,
        })
    }
    fn out_size(&self) -> usize {
        (self.size + 2 * self.pad - self.kernel) / self.stride + 1
    }
    /// `[size, size, input]` to `[out, out, outputs]`, zeros around it.
    fn apply(&self, x: &[f32]) -> Vec<f32> {
        let n = self.out_size();
        let mut out = Vec::with_capacity(n * n * self.outputs);
        for row in 0..n {
            for column in 0..n {
                let start = out.len();
                out.extend_from_slice(&self.bias);
                let out = &mut out[start..];
                for ky in 0..self.kernel {
                    let Some(y) = (row * self.stride + ky)
                        .checked_sub(self.pad)
                        .filter(|y| *y < self.size)
                    else {
                        continue;
                    };
                    for kx in 0..self.kernel {
                        let Some(x_at) = (column * self.stride + kx)
                            .checked_sub(self.pad)
                            .filter(|x| *x < self.size)
                        else {
                            continue;
                        };
                        let values = &x[(y * self.size + x_at) * self.input..][..self.input];
                        let weights =
                            &self.weight[(ky * self.kernel + kx) * self.input * self.outputs..];
                        for (value, weight) in values.iter().zip(weights.chunks_exact(self.outputs))
                        {
                            add_scaled(out, *value, weight);
                        }
                    }
                }
            }
        }
        out
    }
}

pub struct Encoder {
    layers: Vec<Conv>,
    position: Vec<f32>,
}
impl Encoder {
    pub fn load(w: &Weights) -> Result<Self, Error> {
        let mut layers: Vec<Conv> = Vec::new();
        let mut size = SIZE;
        for (index, pad) in [(0, 2), (2, 1), (4, 1), (6, 1)] {
            let layer = Conv::load(w, index, 2, pad, size)?;
            size = layer.out_size();
            layers.push(layer);
        }
        Ok(Self {
            layers,
            position: w.values("side_enc.position")?,
        })
    }
    /// `[50, 32]` tokens of a frame's strips and those 10 frames before.
    #[must_use]
    pub fn tokens(&self, now: &[u8], before: &[u8]) -> Vec<f32> {
        let normal = |strip: &[u8]| -> Vec<f32> {
            let mean = strip.iter().map(|&p| u32::from(p)).sum::<u32>() as f32 / strip.len() as f32;
            let x: Vec<f32> = strip.iter().map(|&p| f32::from(p) - mean).collect();
            let scale = 1. / ((crate::math::dot(&x, &x) / (strip.len() - 1) as f32).sqrt() + 4.);
            x.into_iter().map(|x| x * scale).collect()
        };
        let mut out = Vec::with_capacity(TOKENS * TOKEN_WIDTH);
        for side in 0..2 {
            let part = side * SIZE * SIZE..(side + 1) * SIZE * SIZE;
            let (now, before) = (normal(&now[part.clone()]), normal(&before[part]));
            let mut x = vec![0.; 2 * SIZE * SIZE];
            for (i, x) in x.chunks_exact_mut(2).enumerate() {
                // The left strip is mirrored: columns run outward on both sides.
                let at = if side == 0 {
                    i / SIZE * SIZE + SIZE - 1 - i % SIZE
                } else {
                    i
                };
                x.copy_from_slice(&[now[at], before[at]]);
            }
            let last = self.layers.len() - 1;
            for (i, layer) in self.layers.iter().enumerate() {
                x = layer.apply(&x);
                if i < last {
                    silu(&mut x);
                }
            }
            out.extend(x);
        }
        out.iter_mut()
            .zip(&self.position)
            .for_each(|(x, p)| *x += p);
        out
    }
}
