//! Side views for the Jetson policy (`parallax/vision/side.py`, `strips.c`):
//! two 80x80 luma strips of the wide camera, 43 deg left and right of
//! calibrated forward, 30 deg wide. Pixels outside the sensor are 0.
use openpilot_jetlink::parallax::SIDE_BYTES;

const SIZE: usize = 80;
const YAW: f64 = 43.;
const FOV: f64 = 30.;
const CY: f64 = 48.;

type Matrix = [[f64; 3]; 3];

fn multiply(a: &Matrix, b: &Matrix) -> Matrix {
    std::array::from_fn(|i| {
        std::array::from_fn(|j| a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j])
    })
}

/// A mapped camera luma plane, read in place like the model warp does.
#[derive(Clone, Copy)]
pub struct Luma<'a> {
    pixels: *const u8,
    stride: usize,
    width: usize,
    height: usize,
    owner: std::marker::PhantomData<&'a [u8]>,
}
impl<'a> Luma<'a> {
    #[cfg(test)]
    fn new(pixels: &'a [u8], stride: usize, width: usize, height: usize) -> Self {
        assert!(width <= stride && stride * height <= pixels.len());
        // SAFETY: checked above; the slice is borrowed for 'a.
        unsafe { Self::from_mapping(pixels.as_ptr(), stride, width, height) }
    }
    /// # Safety
    /// `stride * height` bytes at `pixels` stay mapped for `'a`, and
    /// `width <= stride`. The camera may write them meanwhile.
    pub unsafe fn from_mapping(
        pixels: *const u8,
        stride: usize,
        width: usize,
        height: usize,
    ) -> Self {
        Self {
            pixels,
            stride,
            width,
            height,
            owner: std::marker::PhantomData,
        }
    }
    /// The 2x2 block at half-size pixel (x, y), summed; outside is None.
    fn block(&self, x: i32, y: i32) -> Option<usize> {
        let (x, y) = (usize::try_from(x).ok()?, usize::try_from(y).ok()?);
        if x >= self.width / 2 || y >= self.height / 2 {
            return None;
        }
        let at = 2 * y * self.stride + 2 * x;
        // SAFETY: both rows and columns are inside the mapping (above).
        let read = |offset: usize| usize::from(unsafe { self.pixels.add(offset).read_volatile() });
        Some(read(at) + read(at + 1) + read(at + self.stride) + read(at + self.stride + 1))
    }
}

pub struct Strips {
    /// The calibration `grid` was made for: camera width, height, focal; rpy.
    key: Option<([f64; 3], [f32; 3])>,
    /// Half-size camera pixel of every strip pixel, left strip first.
    grid: Vec<[f64; 2]>,
    /// Limited-range luma of a 2x2 sum to the full range used in training.
    range: [u8; 1021],
}
impl Default for Strips {
    fn default() -> Self {
        Self {
            key: None,
            grid: Vec::with_capacity(SIDE_BYTES),
            range: std::array::from_fn(|sum| {
                ((sum as f64 / 4. - 16.) * 255. / 219.)
                    .round_ties_even()
                    .clamp(0., 255.) as u8
            }),
        }
    }
}
impl Strips {
    fn calibrate(&mut self, camera: [f64; 3], rpy: [f32; 3]) {
        if self.key == Some((camera, rpy)) {
            return;
        }
        let [width, height, focal] = camera;
        let half = [
            [focal * 0.5, 0., width / 2. * 0.5],
            [0., focal * 0.5, height / 2. * 0.5],
            [0., 0., 1.],
        ];
        let view = [[0., 1., 0.], [0., 0., 1.], [1., 0., 0.]];
        let device = crate::bus::rotation(rpy.map(f64::from));
        let camera_from_calib = multiply(&multiply(&half, &view), &device);
        let size = SIZE as f64;
        let focal = size / 2. / (FOV / 2.).to_radians().tan();
        let ray = [
            [0., 0., 1.],
            [1. / focal, 0., -size / 2. / focal],
            [0., 1. / focal, -CY / focal],
        ];
        self.grid.clear();
        for side in [-1., 1.] {
            let (sin, cos) = (side * YAW).to_radians().sin_cos();
            let yaw = [[cos, -sin, 0.], [sin, cos, 0.], [0., 0., 1.]];
            let m = multiply(&multiply(&camera_from_calib, &yaw), &ray);
            for v in 0..SIZE {
                for u in 0..SIZE {
                    let (u, v) = (u as f64, v as f64);
                    let [x, y, z] = m.map(|row| row[0] * u + row[1] * v + row[2]);
                    self.grid.push([x / z, y / z]);
                }
            }
        }
        self.key = Some((camera, rpy));
    }

    pub fn extract(&mut self, luma: Luma<'_>, camera: [f64; 3], rpy: [f32; 3]) -> [u8; SIDE_BYTES] {
        self.calibrate(camera, rpy);
        let (width, height) = ((luma.width / 2) as f64, (luma.height / 2) as f64);
        let mut strips = [0; SIDE_BYTES];
        for (pixel, &[u, v]) in strips.iter_mut().zip(&self.grid) {
            if !(u > -1. && u < width && v > -1. && v < height) {
                continue;
            }
            let (x, y) = (u.floor(), v.floor());
            let (fx, fy) = (u - x, v - y);
            let (x, y) = (x as i32, y as i32);
            let level = |dx, dy| {
                luma.block(x + dx, y + dy)
                    .map_or(0., |sum| f64::from(self.range[sum]))
            };
            *pixel = (0.5
                + level(0, 0) * ((1. - fx) * (1. - fy))
                + level(1, 0) * (fx * (1. - fy))
                + level(0, 1) * ((1. - fx) * fy)
                + level(1, 1) * (fx * fy)) as u8;
        }
        strips
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const CAMERA: [f64; 3] = [1344., 760., 425.25];

    #[test]
    fn a_flat_image_stays_flat_inside_the_sensor_and_black_outside() {
        let image = vec![200; 1408 * 760];
        let luma = Luma::new(&image, 1408, 1344, 760);
        let mut strips = Strips::default();
        let out = strips.extract(luma, CAMERA, [0., -0.025, 0.025]);
        // (200 - 16) * 255 / 219 = 214.2
        let right = &out[SIDE_BYTES / 2..];
        assert!(right
            .chunks(SIZE)
            .all(|row| row[..20].iter().all(|&p| p == 214)));
        assert!(out
            .chunks(SIZE)
            .any(|row| row[SIZE - 1] == 0 || row[0] == 0));
        let grid = strips.grid.clone();
        strips.extract(luma, CAMERA, [0., -0.025, 0.035]);
        assert_ne!(strips.grid, grid);
    }

    /// `cases/side.json` beside this test comes from carrot's side.py.
    #[test]
    fn strips_match_the_python_sampler() {
        let fixture: serde_json::Value =
            serde_json::from_slice(include_bytes!("fixtures/side.json")).unwrap();
        // The same image on both ends: a fixed linear congruential sequence.
        let mut state = 7u32;
        let image: Vec<u8> = (0..1408 * 760)
            .map(|_| {
                state = state.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                (state >> 24) as u8
            })
            .collect();
        let mut strips = Strips::default();
        for case in fixture.as_array().unwrap() {
            let rpy: [f32; 3] = serde_json::from_value(case["rpy"].clone()).unwrap();
            let expected: Vec<u8> = serde_json::from_value(case["sampled"].clone()).unwrap();
            let out = strips.extract(Luma::new(&image, 1408, 1344, 760), CAMERA, rpy);
            let sampled: Vec<u8> = out.iter().step_by(37).copied().collect();
            assert_eq!(sampled, expected, "{rpy:?}");
            let digest: u64 = out.iter().enumerate().fold(0, |sum, (i, &p)| {
                (sum + (i as u64 + 1) * u64::from(p)) % 1_000_000_007
            });
            assert_eq!(digest, case["digest"], "{rpy:?}");
        }
    }
}
