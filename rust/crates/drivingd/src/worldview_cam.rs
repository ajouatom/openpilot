//! CPU camera paths for the extended WorldView graphs. Keep the VisionIPC stride
//! and UV offset separate: both planes can be padded on the device.
use crate::camera::Image;
use openpilot_jetlink::{
    contract::WARPED_BYTES, model_spec::WorldViewMode, runtime::CameraWorker, Error,
};
use openpilot_msgq::VisionMetadata;
use std::thread;

pub const ROI_BYTES: usize = 3 * 384 * 512 + 4;
type Rgb = [u8; 3];

struct Snapshot {
    pixels: Vec<u8>,
    layout: Option<VisionMetadata>,
}

impl Snapshot {
    fn new(len: usize) -> Self {
        // Touch the pages on the RPC worker before the first camera copy.
        Self {
            pixels: vec![128; len],
            layout: None,
        }
    }

    fn capture(&mut self, image: &Image) {
        image.snapshot_into(&mut self.pixels);
        self.layout = Some(image.layout);
    }

    fn nv12(&self) -> Result<Nv12<'_>, Error> {
        let layout = self
            .layout
            .ok_or(Error::Contract("missing NV12 snapshot"))?;
        Ok(Nv12 {
            pixels: &self.pixels,
            width: layout.width,
            height: layout.height,
            stride: layout.stride,
            uv_offset: layout.uv_offset,
        })
    }
}

/// Only owned pixels and per-frame metadata cross the thread boundary.
pub struct CameraFrame {
    pub warped: Vec<u8>,
    main: Snapshot,
    extra: Snapshot,
    calibrated: Option<[f64; 3]>,
}

impl AsRef<[u8]> for CameraFrame {
    fn as_ref(&self) -> &[u8] {
        &self.warped
    }
}

impl CameraFrame {
    pub fn capture(&mut self, main: &Image, extra: Option<&Image>, calibrated: Option<[f64; 3]>) {
        self.calibrated = calibrated;
        self.main.capture(main);
        if let Some(extra) = extra {
            self.extra.capture(extra);
        } else {
            self.extra.layout = None;
        }
    }
}

pub struct WorldViewCamPrep {
    main_len: usize,
    extra_len: usize,
    native: NativeWarp,
}

impl WorldViewCamPrep {
    pub fn new(main_len: usize, extra_len: usize) -> Self {
        Self {
            main_len,
            extra_len,
            native: NativeWarp::default(),
        }
    }
}

impl CameraWorker for WorldViewCamPrep {
    type Frame = CameraFrame;

    fn allocate(&self, mode: WorldViewMode, warped_bytes: usize) -> CameraFrame {
        let (main, extra, warped) = match mode {
            WorldViewMode::None | WorldViewMode::UnifiedV1 => (0, 0, 0),
            WorldViewMode::DualWideV2 => (self.main_len, 0, warped_bytes),
            WorldViewMode::NativeRgbV3 { .. } => (self.main_len, self.extra_len, warped_bytes),
        };
        CameraFrame {
            warped: vec![0; warped],
            main: Snapshot::new(main),
            extra: Snapshot::new(extra),
            calibrated: None,
        }
    }

    fn warp(&mut self, mode: WorldViewMode, frame: &mut CameraFrame) -> Result<(), Error> {
        match mode {
            WorldViewMode::None | WorldViewMode::UnifiedV1 => {}
            WorldViewMode::DualWideV2 => {
                crop_roi_c_tri384(
                    frame.main.nv12()?,
                    frame.calibrated,
                    &mut frame.warped[WARPED_BYTES..],
                );
            }
            WorldViewMode::NativeRgbV3 { height, width } => {
                self.native
                    .warp_native_rgb(
                        frame.main.nv12()?,
                        frame.extra.nv12()?,
                        frame.calibrated,
                        height,
                        width,
                        &mut frame.warped,
                    )
                    .map_err(Error::Contract)?;
            }
        }
        Ok(())
    }
}

#[derive(Clone, Copy)]
pub struct Nv12<'a> {
    pub pixels: &'a [u8],
    pub width: usize,
    pub height: usize,
    pub stride: usize,
    pub uv_offset: usize,
}

impl Nv12<'_> {
    fn checked_focals(self) -> Option<[f64; 2]> {
        let f = match (self.width, self.height) {
            (1928, 1208) => [2648., 567.],
            (1344, 760) => [1141.5, 425.25],
            _ => return None,
        };
        let end = self
            .uv_offset
            .checked_add(self.stride.checked_mul(self.height / 2 - 1)?)?
            .checked_add(self.width)?;
        (self.stride >= self.width
            && self.uv_offset >= self.stride.checked_mul(self.height)?
            && end <= self.pixels.len())
        .then_some(f)
    }

    // Called only on validated rows and columns. Chroma belongs to the sensor's
    // 2x2 tile, even if the calibrated ROI starts on an odd pixel.
    fn rgb_row(self, y: usize, x: usize, dest: &mut [Rgb]) {
        let luma = &self.pixels[y * self.stride + x..][..dest.len()];
        let uv = &self.pixels[self.uv_offset + y / 2 * self.stride..][..self.width];
        for (i, (dst, &v)) in dest.iter_mut().zip(luma).enumerate() {
            let k = (x + i) & !1;
            *dst = rgb(v, uv[k], uv[k + 1]);
        }
    }
}

// BT.601 limited range, using the same 20-bit coefficients and saturating
// rounding as OpenCV COLOR_YUV2RGB_NV12. Clip before filtering, as in rgb24.
#[inline]
fn rgb(y: u8, u: u8, v: u8) -> Rgb {
    let y = 1_220_542 * i32::from(y.saturating_sub(16)) + (1 << 19);
    let u = i32::from(u) - 128;
    let v = i32::from(v) - 128;
    [
        y + 1_673_527 * v,
        y - 409_993 * u - 852_492 * v,
        y + 2_116_026 * u,
    ]
    .map(|n| (n >> 20).clamp(0, 255) as u8)
}

#[derive(Debug, PartialEq, Eq)]
struct Band {
    x: usize,
    y: usize,
    width: usize,
    height: usize,
    rows: usize,
}

fn boxes(frame: Nv12<'_>, rpy: [f64; 3]) -> Option<[Band; 3]> {
    let f = frame.checked_focals()?[0];
    let [_, pitch, yaw] = rpy;
    if !rpy.iter().all(|v| v.is_finite()) || yaw.cos().abs() <= 0.1 {
        return None;
    }
    let cx = frame.width as f64 * 0.5 + f * yaw.tan();
    let cy = frame.height as f64 * 0.5 - f * pitch.tan() / yaw.cos();
    if !cx.is_finite() || !cy.is_finite() {
        return None;
    }
    let bands = if frame.width == 1928 {
        [
            (-530, 240, 1280, 96),
            (-314, 240, 640, 192),
            (100, 256, 1024, 96),
        ]
    } else {
        [
            (-320, 144, 768, 96),
            (-200, 192, 512, 192),
            (40, 160, 1024, 96),
        ]
    };
    Some(bands.map(|(top, height, width, rows)| Band {
        x: ((cx - width as f64 * 0.5).round_ties_even() as usize).min(frame.width - width),
        y: ((cy + f64::from(top)).round_ties_even() as usize).min(frame.height - height),
        width,
        height,
        rows,
    }))
}

// All C_tri384 footprints span at most four sensor pixels along either axis.
// Compute overlaps in integral units of 1/out pixel to avoid drifting edges.
fn area(i: usize, src: usize, out: usize) -> (usize, [f32; 4]) {
    let left = i * src;
    let right = left + src;
    let start = left / out;
    let weights = std::array::from_fn(|j| {
        let a = (start + j) * out;
        (a + out).min(right).saturating_sub(a.max(left)) as f32 / src as f32
    });
    (start, weights)
}

/// Writes planar C_tri384 RGB followed by [valid, 0, 0, 0]. Invalid frames
/// must clear the previous crop as the input buffer is reused.
pub fn crop_roi_c_tri384(frame: Nv12<'_>, rpy: Option<[f64; 3]>, dest: &mut [u8]) {
    const PLANE: usize = 384 * 512;
    let Some(bands) = rpy
        .and_then(|rpy| boxes(frame, rpy))
        .filter(|_| dest.len() == ROI_BYTES)
    else {
        dest.fill(0);
        return;
    };
    let mut offset = 0;
    let mut row = [[0u8; 3]; 1280 + 3];
    for band in bands {
        let columns: [_; 512] = std::array::from_fn(|i| area(i, band.width, 512));
        for i in 0..band.rows {
            let (y, weights) = area(i, band.height, band.rows);
            let mut sums = [[0f32; 3]; 512];
            for (j, wy) in weights.into_iter().enumerate().take_while(|(_, w)| *w > 0.) {
                frame.rgb_row(band.y + y + j, band.x, &mut row[..band.width]);
                for (sum, &(x, wx)) in sums.iter_mut().zip(&columns) {
                    let pixels = &row[x..x + 4];
                    for c in 0..3 {
                        let v = (0..4).map(|k| f32::from(pixels[k][c]) * wx[k]).sum::<f32>();
                        sum[c] += wy * v;
                    }
                }
            }
            for (x, pixel) in sums.iter().enumerate() {
                for c in 0..3 {
                    dest[c * PLANE + offset + x] = pixel[c].round_ties_even() as u8;
                }
            }
            offset += 512;
        }
    }
    dest[3 * PLANE..].copy_from_slice(&[1, 0, 0, 0]);
}

type Matrix = [[f64; 3]; 3];

fn mul(a: Matrix, b: Matrix) -> Matrix {
    std::array::from_fn(|i| {
        std::array::from_fn(|j| a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j])
    })
}

#[derive(Clone, Copy, PartialEq)]
struct Geometry {
    sw: usize,
    sh: usize,
    h: usize,
    wide: bool,
    focal: f64,
    rpy: [f64; 3],
}

impl Geometry {
    // K_src @ V @ Rz @ Ry @ Rx @ inv(K_out @ V) maps output to sensor.
    fn matrix(self) -> Matrix {
        let [(sr, cr), (sp, cp), (sy, cy)] = self.rpy.map(f64::sin_cos);
        let rx = [[1., 0., 0.], [0., cr, -sr], [0., sr, cr]];
        let ry = [[cp, 0., sp], [0., 1., 0.], [-sp, 0., cp]];
        let rz = [[cy, -sy, 0.], [sy, cy, 0.], [0., 0., 1.]];
        let src = [
            [self.sw as f64 / 2., self.focal, 0.],
            [self.sh as f64 / 2., 0., self.focal],
            [1., 0., 0.],
        ];
        let (f, y) = if self.wide {
            (164., 136.)
        } else {
            (1090., 202.)
        };
        let scale = self.h as f64 / 256.;
        let inv = [
            [0., 0., 1.],
            [1. / (f * scale), 0., -256. / f],
            [0., 1. / (f * scale), -y / f],
        ];
        mul(mul(src, mul(mul(rz, ry), rx)), inv)
    }
}

// INTER_LINEAR uses 5 fractional bits per axis. Offset points into a
// black-bordered RGB plane, so an edge footprint can be partially visible.
#[derive(Clone, Copy)]
struct Sample {
    offset: u32,
    fx: u8,
    fy: u8,
}

#[derive(Default)]
struct CameraWarp {
    #[cfg(test)]
    trace: Option<worker_tests::Trace>,
    geometry: Option<Geometry>,
    samples: Vec<Sample>,
    rgb: Vec<Rgb>,
    stride: usize,
    half: bool,
    bounds: [usize; 4],
}

impl CameraWarp {
    fn project(&mut self, g: Geometry) {
        if self.geometry == Some(g) {
            return;
        }
        let mut m = g.matrix();
        self.half = m[0][0] > 1.7;
        if self.half {
            m = mul([[0.5, 0., -0.25], [0., 0.5, -0.25], [0., 0., 1.]], m);
        }
        let w = g.sw >> usize::from(self.half);
        let h = g.sh >> usize::from(self.half);
        // Only a different plane layout needs a new black border. If only
        // rpy changed, run() overwrites every pixel touched by the new LUT.
        if self.stride != w + 2 || self.rgb.len() != (h + 2) * (w + 2) {
            self.stride = w + 2;
            self.rgb.clear();
            self.rgb.resize((h + 2) * self.stride, [0; 3]);
        }
        self.samples.clear();
        self.samples.reserve(2 * g.h * g.h);
        let (mut x0, mut y0, mut x1, mut y1) = (w, h, 0, 0);
        for v in 0..g.h {
            let row = m.map(|r| r[1] * v as f64 + r[2]);
            for u in 0..2 * g.h {
                let ray = |i: usize| row[i] + m[i][0] * u as f64;
                let k = 32. / ray(2);
                let sx = (ray(0) * k).round_ties_even();
                let sy = (ray(1) * k).round_ties_even();
                if !(-32.0..(w * 32) as f64).contains(&sx)
                    || !(-32.0..(h * 32) as f64).contains(&sy)
                {
                    self.samples.push(Sample {
                        offset: 0,
                        fx: 0,
                        fy: 0,
                    });
                    continue;
                }
                let (ix, iy) = ((sx as i32 + 32) as usize, (sy as i32 + 32) as usize);
                let (x, y) = (ix >> 5, iy >> 5);
                x0 = x0.min(x.saturating_sub(1));
                y0 = y0.min(y.saturating_sub(1));
                x1 = x1.max((x + 1).min(w));
                y1 = y1.max((y + 1).min(h));
                self.samples.push(Sample {
                    offset: (y * self.stride + x) as u32,
                    fx: (ix & 31) as u8,
                    fy: (iy & 31) as u8,
                });
            }
        }
        self.bounds = [x0, y0, x1, y1];
        self.geometry = Some(g);
    }

    fn run(&mut self, frame: Nv12<'_>, g: Geometry, dest: &mut [u8]) {
        #[cfg(test)]
        let started = std::time::Instant::now();
        self.project(g);
        #[cfg(test)]
        let cpu = rustix::thread::sched_getcpu();
        let [x0, y0, x1, y1] = self.bounds;
        for y in y0..y1 {
            let base = (y + 1) * self.stride + x0 + 1;
            let row = &mut self.rgb[base..base + x1 - x0];
            if self.half {
                // One 2x2 luma tile shares a UV pair. Average its four RGB24
                // samples (including clipping) as warp.py's INTER_AREA does.
                let start = y * 2 * frame.stride + 2 * x0;
                let top = &frame.pixels[start..][..2 * row.len()];
                let bottom = &frame.pixels[start + frame.stride..][..top.len()];
                let uv = &frame.pixels[frame.uv_offset + y * frame.stride + 2 * x0..][..top.len()];
                for (i, pixel) in row.iter_mut().enumerate() {
                    let k = i * 2;
                    let colors = [top[k], top[k + 1], bottom[k], bottom[k + 1]]
                        .map(|l| rgb(l, uv[k], uv[k + 1]));
                    *pixel = std::array::from_fn(|c| {
                        ((colors.iter().map(|p| u16::from(p[c])).sum::<u16>() + 2) >> 2) as u8
                    });
                }
            } else {
                frame.rgb_row(y, x0, row);
            }
        }
        let n = self.samples.len();
        let (red, rest) = dest.split_at_mut(n);
        let (green, blue) = rest.split_at_mut(n);
        for (i, sample) in self.samples.iter().enumerate() {
            let k = sample.offset as usize;
            let top = &self.rgb[k..k + 2];
            let bottom = &self.rgb[k + self.stride..k + self.stride + 2];
            let x = u32::from(sample.fx);
            let y = u32::from(sample.fy);
            let channel = |c: usize| {
                let mix = |row: &[Rgb]| u32::from(row[0][c]) * (32 - x) + u32::from(row[1][c]) * x;
                ((mix(top) * (32 - y) + mix(bottom) * y + 512) >> 10) as u8
            };
            red[i] = channel(0);
            green[i] = channel(1);
            blue[i] = channel(2);
        }
        #[cfg(test)]
        {
            self.trace = Some(worker_tests::Trace {
                started,
                cpu,
                ended: std::time::Instant::now(),
                mask: rustix::thread::sched_getaffinity(None).unwrap(),
                policy: worker_tests::current_policy(),
            });
        }
    }
}

#[derive(Default)]
pub struct NativeWarp {
    road: CameraWarp,
    wide: CameraWarp,
}

impl NativeWarp {
    /// On failure the caller must discard the frame and use local inference.
    pub fn warp_native_rgb(
        &mut self,
        road: Nv12<'_>,
        wide: Nv12<'_>,
        rpy: Option<[f64; 3]>,
        height: usize,
        width: usize,
        dest: &mut Vec<u8>,
    ) -> Result<(), &'static str> {
        let rpy = rpy.unwrap_or([0.; 3]);
        if !(256..=640).contains(&height)
            || !height.is_multiple_of(2)
            || width != 2 * height
            || !rpy.iter().all(|v| v.is_finite())
        {
            return Err("invalid native RGB geometry");
        }
        let geometry = |frame: Nv12<'_>, wide: bool| -> Result<Geometry, &'static str> {
            let focal =
                frame.checked_focals().ok_or("invalid native NV12 frame")?[usize::from(wide)];
            Ok(Geometry {
                sw: frame.width,
                sh: frame.height,
                h: height,
                wide,
                focal,
                rpy,
            })
        };
        let a = geometry(road, false)?;
        let b = geometry(wide, true)?;
        dest.resize(6 * height * width, 0);
        let (first, second) = dest.split_at_mut(3 * height * width);
        thread::scope(|scope| {
            // Inherit jetlink-rpc's already widened mask. Widening a second
            // time here would add the excluded realtime frame core back.
            let worker = thread::Builder::new()
                .spawn_scoped(scope, || self.wide.run(wide, b, second))
                .map_err(|_| "native wide warp unavailable")?;
            self.road.run(road, a, first);
            worker.join().map_err(|_| "native wide warp failed")
        })
    }
}

#[cfg(test)]
mod worker_tests;

#[cfg(test)]
mod tests {
    use super::*;

    fn gradient(w: usize, h: usize) -> Vec<u8> {
        // Nontrivial row stride and padding between the luma and chroma planes.
        let stride = w + 32;
        let offset = (h + 8) * stride;
        let mut pixels = vec![0xaa; offset + (h / 2 - 1) * stride + w];
        for y in 0..h {
            for x in 0..w {
                pixels[y * stride + x] = (16 + (2 * x + 3 * y) % 220) as u8;
            }
        }
        for y in 0..h / 2 {
            for x in 0..w / 2 {
                pixels[offset + y * stride + 2 * x] = (64 + x % 128) as u8;
                pixels[offset + y * stride + 2 * x + 1] = (64 + y % 128) as u8;
            }
        }
        pixels
    }
    fn frame(pixels: &[u8], width: usize, height: usize) -> Nv12<'_> {
        Nv12 {
            pixels,
            width,
            height,
            stride: width + 32,
            uv_offset: (height + 8) * (width + 32),
        }
    }

    fn sums(bytes: &[u8], plane: usize) -> Vec<u64> {
        bytes
            .chunks_exact(plane)
            .map(|p| p.iter().map(|&v| u64::from(v)).sum())
            .collect()
    }

    const RPY: [f64; 3] = [0.02, -0.03, 0.04];

    #[test]
    fn calibrated_roi_matches_python_boxes_and_rgb_planes() {
        // roi_geometry.crop on the same gradient decoded by OpenCV 4.11.
        let mut dest = vec![0xff; ROI_BYTES];
        for (w, h, expected, rgb) in [
            (
                1928,
                1208,
                [
                    [430, 154, 1280, 240],
                    [750, 370, 640, 240],
                    [558, 784, 1024, 256],
                ],
                [24973504, 25263363, 24123881],
            ),
            (
                1344,
                760,
                [
                    [334, 94, 768, 144],
                    [462, 214, 512, 192],
                    [206, 454, 1024, 160],
                ],
                [24535808, 25418973, 24950489],
            ),
        ] {
            let pixels = gradient(w, h);
            let camera = frame(&pixels, w, h);
            assert_eq!(
                boxes(camera, RPY)
                    .unwrap()
                    .map(|b| [b.x, b.y, b.width, b.height]),
                expected
            );
            crop_roi_c_tri384(camera, Some(RPY), &mut dest);
            assert_eq!(sums(&dest, 384 * 512), rgb);
            assert_eq!(&dest[ROI_BYTES - 4..], [1, 0, 0, 0]);
        }
    }

    #[test]
    fn native_reuses_luts_and_reprojects_on_calibration_change() {
        // warp.py, legacy=False. At this scale only wide is prefiltered.
        let pixels = gradient(1344, 760);
        let camera = frame(&pixels, 1344, 760);
        let mut warp = NativeWarp::default();
        let mut dest = Vec::new();
        warp.warp_native_rgb(camera, camera, None, 256, 512, &mut dest)
            .unwrap();
        assert_eq!(
            sums(&dest, 256 * 512),
            [16848943, 16651896, 16797627, 16089024, 17160808, 16257752]
        );
        assert!(!warp.road.half && warp.wide.half);
        let ptrs = (
            dest.as_ptr(),
            warp.road.samples.as_ptr(),
            warp.wide.rgb.as_ptr(),
        );
        for _ in 0..2 {
            warp.warp_native_rgb(camera, camera, Some(RPY), 256, 512, &mut dest)
                .unwrap();
            assert_eq!(
                sums(&dest, 256 * 512),
                [16934132, 16513864, 17010850, 15941490, 16254212, 16038551]
            );
            assert_eq!(
                ptrs,
                (
                    dest.as_ptr(),
                    warp.road.samples.as_ptr(),
                    warp.wide.rgb.as_ptr()
                )
            );
        }
    }

    #[test]
    fn invalid_nv12_or_calibration_cannot_reuse_a_valid_roi() {
        let pixels = gradient(1344, 760);
        let camera = frame(&pixels, 1344, 760);
        let mut dest = vec![1; ROI_BYTES];
        let mut warp = NativeWarp::default();
        for bad in [
            Nv12 {
                pixels: &pixels[..pixels.len() - 1],
                ..camera
            },
            Nv12 {
                width: usize::MAX,
                ..camera
            },
            Nv12 {
                height: 761,
                ..camera
            },
            Nv12 {
                stride: usize::MAX,
                ..camera
            },
            Nv12 {
                stride: 16,
                ..camera
            },
            Nv12 {
                uv_offset: 1,
                ..camera
            },
            Nv12 {
                uv_offset: usize::MAX,
                ..camera
            },
        ] {
            dest.fill(1);
            crop_roi_c_tri384(bad, Some(RPY), &mut dest);
            assert!(dest.iter().all(|&x| x == 0));
            assert!(warp
                .warp_native_rgb(camera, bad, Some(RPY), 518, 1036, &mut dest)
                .is_err());
        }
        for rpy in [
            None,
            Some([f64::NAN; 3]),
            Some([0., 0., std::f64::consts::FRAC_PI_2]),
        ] {
            dest.fill(1);
            crop_roi_c_tri384(camera, rpy, &mut dest);
            assert!(dest.iter().all(|&x| x == 0));
        }
        assert!(warp
            .warp_native_rgb(camera, camera, Some([f64::NAN; 3]), 256, 512, &mut dest)
            .is_err());
        assert!(warp
            .warp_native_rgb(camera, camera, None, usize::MAX, 1, &mut dest)
            .is_err());
        crop_roi_c_tri384(camera, Some(RPY), &mut dest[..4]);
    }
}
