//! The 4.5-20 m row-aligned YCbCr strip (strip_extractor.Extractor / profile_scanner.strip_geometry), bit for bit.
//!
//! Each numpy / OpenCV step is reproduced with its own arithmetic: numpy's arange fill and interp, OpenCV's
//! INTER_LINEAR remap on 8-bit images (1/32 pixel map rounding, 2^15 weights, BORDER_REPLICATE), the exact 4:1 column
//! box mean truncated to uint8, and the row resize (INTER_AREA table for more than `rows` source rows, INTER_LINEAR's
//! 11-bit fixed point for fewer). The OpenCV rules were matched against cv2 4.13 (the M8 replay); the device's OpenCV
//! build (KleidiCV) is not checked here.

pub const NEAR_M: f64 = 4.5;
pub const FAR_M: f64 = 20.;
pub const SUB: usize = 4;
pub const HOOD_FRACTION: f64 = 0.86;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StripShape {
    pub half_m: f64,
    pub cols: usize,
    pub rows: usize,
}

pub const DEFAULT_STRIP: StripShape = StripShape {
    half_m: 1.,
    cols: 128,
    rows: 128,
};

/// A lane line as the model gives it (float32 values read as Python floats).
#[derive(Clone, Debug, Default)]
pub struct LineF64 {
    pub x: Vec<f64>,
    pub y: Vec<f64>,
    pub z: Vec<f64>,
}

/// One NV12 frame: the Y plane and the interleaved CbCr plane, each with its row stride.
pub struct Nv12<'a> {
    pub width: usize,
    pub height: usize,
    pub stride: usize,
    pub y: &'a [u8],
    pub uv: &'a [u8],
}

impl<'a> Nv12<'a> {
    /// The VisionIPC buffer layout: Y rows of `stride` bytes, CbCr from `uv_offset` (marking_daemon.planes).
    pub fn from_buffer(
        data: &'a [u8],
        width: usize,
        height: usize,
        stride: usize,
        uv_offset: usize,
    ) -> Option<Self> {
        if width % 2 != 0
            || height % 2 != 0
            || stride < width
            || data.len() < uv_offset + stride * (height / 2)
            || uv_offset < stride * height
        {
            return None;
        }
        Some(Nv12 {
            width,
            height,
            stride,
            y: &data[..stride * height],
            uv: &data[uv_offset..uv_offset + stride * (height / 2)],
        })
    }
}

type Mat3 = [[f64; 3]; 3];

fn matmul(a: &Mat3, b: &Mat3) -> Mat3 {
    let mut out = [[0.; 3]; 3];
    for (r, row) in out.iter_mut().enumerate() {
        for (c, v) in row.iter_mut().enumerate() {
            *v = a[r][0] * b[0][c] + a[r][1] * b[1][c] + a[r][2] * b[2][c];
        }
    }
    out
}

/// profile_scanner.projection: K @ view_frame_from_device_frame @ rot_from_euler(rpy).
pub fn projection(rpy: [f64; 3], k: &Mat3) -> Mat3 {
    let (cx, sx) = (rpy[0].cos(), rpy[0].sin());
    let (cy, sy) = (rpy[1].cos(), rpy[1].sin());
    let (cz, sz) = (rpy[2].cos(), rpy[2].sin());
    let rx = [[1., 0., 0.], [0., cx, -sx], [0., sx, cx]];
    let ry = [[cy, 0., sy], [0., 1., 0.], [-sy, 0., cy]];
    let rz = [[cz, -sz, 0.], [sz, cz, 0.], [0., 0., 1.]];
    let rot = matmul(&matmul(&rz, &ry), &rx);
    let view = [[0., 1., 0.], [0., 0., 1.], [1., 0., 0.]]; // device_frame_from_view_frame.T
    matmul(&matmul(k, &view), &rot)
}

fn project(m: &Mat3, p: [f64; 3], r: usize) -> f64 {
    p[0] * m[r][0] + p[1] * m[r][1] + p[2] * m[r][2]
}

/// numpy.arange(start, stop, step) for float64 (length from the ceil, values start + i*(buffer[1] - start)).
fn arange(start: f64, stop: f64, step: f64) -> Vec<f64> {
    let len = ((stop - start) / step).ceil().max(0.) as usize;
    let mut out = Vec::with_capacity(len);
    if len > 0 {
        out.push(start);
    }
    if len > 1 {
        out.push(start + step);
    }
    let delta = start + step - start;
    for i in 2..len {
        out.push(start + i as f64 * delta);
    }
    out
}

pub fn distances() -> Vec<f64> {
    arange(NEAR_M, FAR_M + 0.001, 0.02)
}

/// numpy.interp for increasing `xp` (binary search, x == xp[j] gives fp[j], slope*(x - xp[j]) + fp[j]).
pub fn interp(x: f64, xp: &[f64], fp: &[f64]) -> f64 {
    let n = xp.len();
    if x.is_nan() {
        return x;
    }
    if x > xp[n - 1] {
        return fp[n - 1];
    }
    if x < xp[0] {
        return fp[0];
    }
    // The largest j with xp[j] <= x.
    let j = xp.partition_point(|&v| v <= x) - 1;
    if j == n - 1 || xp[j] == x {
        return fp[j];
    }
    let slope = (fp[j + 1] - fp[j]) / (xp[j + 1] - xp[j]);
    let r = slope * (x - xp[j]) + fp[j];
    if r.is_nan() {
        let r2 = slope * (x - xp[j + 1]) + fp[j + 1];
        if r2.is_nan() && fp[j] == fp[j + 1] {
            return fp[j];
        }
        return r2;
    }
    r
}

/// The integer source rows of a line (Extractor.rows): (ys, d, lat, zz), or None when its geometry is unusable.
#[derive(Default)]
pub struct Rows {
    pub ys: Vec<i64>,
    pub d: Vec<f64>,
    pub lat: Vec<f64>,
    pub zz: Vec<f64>,
}

/// Validates projected endpoint finiteness, row ordering (`top <= bottom`), and minimum
/// 9-row height (`bottom - top >= 8`) without any possibility of integer overflow or wrapping.
/// Shared by both `row_bounds()` and `rows_into()`.
fn clamp_row_span(v_near: f64, v_far: f64, height: usize) -> Option<(usize, usize)> {
    if !v_near.is_finite() || !v_far.is_finite() || !(v_far < v_near) {
        return None;
    }
    let h_i64 = i64::try_from(height).ok()?;
    if h_i64 < 9 {
        return None;
    }
    let hood = (height as f64 * HOOD_FRACTION) as i64 - 1;
    let max_row = hood.min(h_i64 - 1);
    if max_row < 8 {
        return None;
    }
    let near_floor = v_near.floor();
    let far_ceil = v_far.ceil();
    if near_floor < 8.0 || far_ceil > max_row as f64 {
        return None;
    }
    let top = (far_ceil as i64).max(0);
    let bottom = (near_floor as i64).min(max_row);
    if top > bottom || bottom.checked_sub(top).is_none_or(|span| span < 8) {
        return None;
    }
    Some((usize::try_from(top).ok()?, usize::try_from(bottom).ok()?))
}

/// Fast O(1) endpoint check returning `(top, bottom)` inclusive Y row bounds matching `rows()`.
/// Returns `None` whenever `rows()` is guaranteed to return `None` (invalid line, `p2 <= 0.1`
/// or non-finite projection at near/far distance, inverted bounds, or fewer than 9 rows).
/// Used by `runtime.rs` to copy only the active NV12 row band instead of the full camera frame.
pub fn row_bounds(line: &LineF64, m: &Mat3, height: usize, dist: &[f64]) -> Option<(usize, usize)> {
    let (x, y, z) = (&line.x, &line.y, &line.z);
    if dist.is_empty()
        || x.len() < 3
        || y.len() != x.len()
        || z.len() != x.len()
        || !x.iter().all(|v| v.is_finite())
        || x.windows(2).any(|w| w[1] - w[0] <= 0.)
        || x[0] > NEAR_M
        || x[x.len() - 1] < FAR_M + 1.
    {
        return None;
    }
    let proj_v = |d: f64| -> Option<f64> {
        let p = [d, interp(d, x, y), interp(d, x, z)];
        let p2 = project(m, p, 2);
        if !p2.is_finite() || p2 <= 0.1 {
            return None;
        }
        let v = project(m, p, 1) / p2;
        v.is_finite().then_some(v)
    };
    let v_near = proj_v(dist[0])?;
    let v_far = proj_v(dist[dist.len() - 1])?;
    clamp_row_span(v_near, v_far, height)
}

fn rows_into(
    line: &LineF64,
    m: &Mat3,
    height: usize,
    dist: &[f64],
    v: &mut Vec<f64>,
    vr: &mut Vec<f64>,
    dr: &mut Vec<f64>,
    out: &mut Rows,
) -> bool {
    let (x, y, z) = (&line.x, &line.y, &line.z);
    if dist.is_empty()
        || x.len() < 3
        || y.len() != x.len()
        || z.len() != x.len()
        || !x.iter().all(|v| v.is_finite())
        || x.windows(2).any(|w| w[1] - w[0] <= 0.)
        || x[0] > NEAR_M
        || x[x.len() - 1] < FAR_M + 1.
    {
        return false;
    }
    v.clear();
    v.reserve(dist.len().saturating_sub(v.capacity()));
    for &d in dist {
        let p = [d, interp(d, x, y), interp(d, x, z)];
        let p2 = project(m, p, 2);
        if !p2.is_finite() || p2 <= 0.1 {
            return false;
        }
        let vi = project(m, p, 1) / p2;
        if !vi.is_finite() {
            return false;
        }
        v.push(vi);
    }
    if v.windows(2).any(|w| w[1] - w[0] >= 0.) {
        return false;
    }
    let Some((top_u, bottom_u)) = clamp_row_span(v[0], v[v.len() - 1], height) else {
        return false;
    };
    let (top, bottom) = (top_u as i64, bottom_u as i64);
    vr.clear();
    vr.extend(v.iter().rev().copied());
    dr.clear();
    dr.extend(dist.iter().rev().copied());
    let nrows = bottom_u - top_u + 1;
    out.ys.clear();
    out.ys.reserve(nrows.saturating_sub(out.ys.capacity()));
    out.ys.extend(top..=bottom);
    out.d.clear();
    out.d.reserve(nrows.saturating_sub(out.d.capacity()));
    out.d
        .extend(out.ys.iter().map(|&r| interp(r as f64, vr, dr)));
    out.lat.clear();
    out.lat.reserve(nrows.saturating_sub(out.lat.capacity()));
    out.lat.extend(out.d.iter().map(|&q| interp(q, x, y)));
    out.zz.clear();
    out.zz.reserve(nrows.saturating_sub(out.zz.capacity()));
    out.zz.extend(out.d.iter().map(|&q| interp(q, x, z)));
    true
}

#[allow(dead_code)]
pub fn rows(line: &LineF64, m: &Mat3, height: usize, dist: &[f64]) -> Option<Rows> {
    let (mut v, mut vr, mut dr) = (Vec::new(), Vec::new(), Vec::new());
    let mut out = Rows::default();
    rows_into(line, m, height, dist, &mut v, &mut vr, &mut dr, &mut out).then_some(out)
}

/// Column sample positions (luma and chroma maps) of one strip: rows x cols*SUB float32.
#[derive(Default)]
pub struct Maps {
    pub rows: usize,
    pub n: usize,
    pub mx: Vec<f32>,
    pub mx_uv: Vec<f32>,
    pub ys: Vec<i64>,
}

fn maps_into(r: &Rows, m: &Mat3, half_m: f64, cols: usize, t: &mut Vec<f64>, out: &mut Maps) {
    let n = cols * SUB;
    if t.len() != n {
        t.clear();
        t.reserve(n.saturating_sub(t.capacity()));
        t.extend((0..n).map(|i| (i as f64 + 0.5) / n as f64));
    }
    let total = r.ys.len() * n;
    out.mx.clear();
    out.mx.reserve(total.saturating_sub(out.mx.capacity()));
    for i in 0..r.ys.len() {
        let edge = |off: f64| {
            let p = [r.d[i], r.lat[i] + off, r.zz[i]];
            project(m, p, 0) / project(m, p, 2)
        };
        let (e0, e1) = (edge(-half_m), edge(half_m));
        let span = e1 - e0;
        out.mx.extend(t.iter().map(|&tj| (e0 + tj * span) as f32));
    }
    out.mx_uv.clear();
    out.mx_uv
        .reserve(total.saturating_sub(out.mx_uv.capacity()));
    out.mx_uv.extend(out.mx.iter().map(|&v| v * 0.5));
    out.ys.clear();
    out.ys.extend_from_slice(&r.ys);
    out.rows = r.ys.len();
    out.n = n;
}

#[allow(dead_code)]
pub fn maps(r: &Rows, m: &Mat3, half_m: f64, cols: usize) -> Maps {
    let mut t = Vec::new();
    let mut out = Maps::default();
    maps_into(r, m, half_m, cols, &mut t, &mut out);
    out
}

/// Reusable per-side extraction buffers so hot-loop strip extraction performs zero heap
/// allocations after warmup and holds bounded memory proportional to a single camera frame.
#[derive(Default)]
pub struct StripScratch {
    v: Vec<f64>,
    vr: Vec<f64>,
    dr: Vec<f64>,
    rows_buf: Rows,
    t: Vec<f64>,
    maps_buf: Maps,
    my_uv: Vec<f32>,
    boxed_y: Vec<u8>,
    boxed_cb: Vec<u8>,
    boxed_cr: Vec<u8>,
    area_tab: Vec<(usize, usize, f32)>,
    area_tab_dims: (usize, usize),
    resize_sum: Vec<f32>,
    resized: Vec<u8>,
}

const TAB_BITS: i32 = 5;
const TAB_SIZE: i32 = 1 << TAB_BITS;
const COEF_BITS: i32 = 15;

/// OpenCV's INTER_LINEAR 2-D weight table for 8-bit remap: (1-a)(1-b), a(1-b), (1-a)b, ab at a, b = i/32, times 2^15.
/// Every product is a multiple of 1/1024, so all entries are exact integers summing to 2^15 (no OpenCV sum fix-up).
fn remap_weights() -> [[i32; 4]; 1024] {
    let mut out = [[0; 4]; 1024];
    let scale = 1. / TAB_SIZE as f32;
    for fy in 0..TAB_SIZE {
        for fx in 0..TAB_SIZE {
            let (a, b) = (fx as f32 * scale, fy as f32 * scale);
            let w = [(1. - b) * (1. - a), (1. - b) * a, b * (1. - a), b * a];
            out[(fy * TAB_SIZE + fx) as usize] =
                w.map(|v| (v * (1 << COEF_BITS) as f32).round_ties_even() as i32);
        }
    }
    out
}

/// cv2.remap(plane, mx, my, INTER_LINEAR, borderMode=BORDER_REPLICATE) of one channel of an 8-bit plane.
/// `channel`/`step`: the byte offset and element step inside a row (interleaved CbCr: 0 or 1, step 2).
#[allow(clippy::too_many_arguments, dead_code)]
fn remap(
    plane: &[u8],
    width: usize,
    height: usize,
    stride: usize,
    channel: usize,
    step: usize,
    mx: &[f32],
    my_row: &[f32],
    n: usize,
    weights: &[[i32; 4]; 1024],
    out: &mut [u8],
) {
    #[cfg(target_arch = "x86_64")]
    if simd() && std::is_x86_feature_detected!("avx2") {
        // SAFETY: AVX2 is present (checked above); every gather is bounds-checked per row inside.
        unsafe {
            remap_avx2(
                plane, width, height, stride, channel, step, mx, my_row, n, weights, out,
            )
        };
        return;
    }
    remap_scalar(
        plane,
        width,
        height,
        stride,
        channel,
        step,
        mx,
        my_row,
        n,
        weights,
        out,
        0..my_row.len(),
    )
}

#[allow(clippy::too_many_arguments, dead_code)]
fn remap_scalar(
    plane: &[u8],
    width: usize,
    height: usize,
    stride: usize,
    channel: usize,
    step: usize,
    mx: &[f32],
    my_row: &[f32],
    n: usize,
    weights: &[[i32; 4]; 1024],
    out: &mut [u8],
    rows: std::ops::Range<usize>,
) {
    let (w1, h1) = (width as i32 - 1, height as i32 - 1);
    let px = |x: i32, y: i32| plane[y as usize * stride + x as usize * step + channel] as i32;
    for r in rows {
        let my = my_row[r];
        let yy = (my * TAB_SIZE as f32).round_ties_even() as i32;
        let (y0, fy) = (yy >> TAB_BITS, yy & (TAB_SIZE - 1));
        let row = &mx[r * n..(r + 1) * n];
        let dst = &mut out[r * n..(r + 1) * n];
        for (j, &m) in row.iter().enumerate() {
            let xx = (m * TAB_SIZE as f32).round_ties_even() as i32;
            let (x0, fx) = (xx >> TAB_BITS, xx & (TAB_SIZE - 1));
            let w = &weights[(fy * TAB_SIZE + fx) as usize];
            let (xa, xb) = (x0.clamp(0, w1), (x0 + 1).clamp(0, w1));
            let (ya, yb) = (y0.clamp(0, h1), (y0 + 1).clamp(0, h1));
            let v = px(xa, ya) * w[0] + px(xb, ya) * w[1] + px(xa, yb) * w[2] + px(xb, yb) * w[3];
            dst[j] = ((v + (1 << (COEF_BITS - 1))) >> COEF_BITS).clamp(0, 255) as u8;
        }
    }
}

/// remap() with AVX2, 8 columns at a time: the same 1/32 rounding (cvtps_epi32 rounds to nearest even, as
/// round_ties_even) and integer weights computed as (32-fx)(32-fy)*32 etc. — the remap_weights() entries exactly.
/// Chunks with a coordinate beyond +-1e6 or NaN (where `as i32` saturates) and rows whose 4-byte gathers could pass
/// the end of the plane go through the scalar form.
#[cfg(target_arch = "x86_64")]
#[target_feature(enable = "avx2")]
#[allow(clippy::too_many_arguments, dead_code)]
unsafe fn remap_avx2(
    plane: &[u8],
    width: usize,
    height: usize,
    stride: usize,
    channel: usize,
    step: usize,
    mx: &[f32],
    my_row: &[f32],
    n: usize,
    weights: &[[i32; 4]; 1024],
    out: &mut [u8],
) {
    use std::arch::x86_64::*;
    let (w1, h1) = (width as i32 - 1, height as i32 - 1);
    let full = n / 8 * 8;
    let v32 = _mm256_set1_ps(TAB_SIZE as f32);
    let lim = _mm256_set1_ps(1e6);
    let absmask = _mm256_castsi256_ps(_mm256_set1_epi32(0x7fff_ffff));
    let (zero, vw1, one) = (
        _mm256_setzero_si256(),
        _mm256_set1_epi32(w1),
        _mm256_set1_epi32(1),
    );
    let (mask31, c32, byte) = (
        _mm256_set1_epi32(TAB_SIZE - 1),
        _mm256_set1_epi32(TAB_SIZE),
        _mm256_set1_epi32(0xff),
    );
    let vstep = _mm256_set1_epi32(step as i32);
    let half = _mm256_set1_epi32(1 << (COEF_BITS - 1));
    for (r, &my) in my_row.iter().enumerate() {
        let yy = (my * TAB_SIZE as f32).round_ties_even() as i32;
        let (y0, fy) = (yy >> TAB_BITS, yy & (TAB_SIZE - 1));
        let (ya, yb) = (y0.clamp(0, h1) as usize, (y0 + 1).clamp(0, h1) as usize);
        let (ra, rb) = (ya * stride + channel, yb * stride + channel);
        if ra.max(rb) + w1 as usize * step + 4 > plane.len() || stride * height > i32::MAX as usize
        {
            remap_scalar(
                plane,
                width,
                height,
                stride,
                channel,
                step,
                mx,
                my_row,
                n,
                weights,
                out,
                r..r + 1,
            );
            continue;
        }
        let vfy = _mm256_set1_epi32(fy);
        let vfy1 = _mm256_sub_epi32(c32, vfy);
        let (pa, pb) = (
            plane.as_ptr().add(ra) as *const i32,
            plane.as_ptr().add(rb) as *const i32,
        );
        let row = &mx[r * n..(r + 1) * n];
        let dst = &mut out[r * n..(r + 1) * n];
        let mut j = 0;
        while j < full {
            let m = _mm256_loadu_ps(row.as_ptr().add(j));
            let ok =
                _mm256_movemask_ps(_mm256_cmp_ps::<_CMP_LE_OQ>(_mm256_and_ps(m, absmask), lim));
            if ok != 0xff {
                for (k, d) in dst[j..j + 8].iter_mut().enumerate() {
                    *d = remap_px(
                        plane,
                        stride,
                        channel,
                        step,
                        w1,
                        ya,
                        yb,
                        fy,
                        row[j + k],
                        weights,
                    );
                }
                j += 8;
                continue;
            }
            let xx = _mm256_cvtps_epi32(_mm256_mul_ps(m, v32));
            let x0 = _mm256_srai_epi32::<TAB_BITS>(xx);
            let fx = _mm256_and_si256(xx, mask31);
            let xa = _mm256_min_epi32(_mm256_max_epi32(x0, zero), vw1);
            let xb = _mm256_min_epi32(_mm256_max_epi32(_mm256_add_epi32(x0, one), zero), vw1);
            let (oa, ob) = (_mm256_mullo_epi32(xa, vstep), _mm256_mullo_epi32(xb, vstep));
            let p00 = _mm256_and_si256(_mm256_i32gather_epi32::<1>(pa, oa), byte);
            let p01 = _mm256_and_si256(_mm256_i32gather_epi32::<1>(pa, ob), byte);
            let p10 = _mm256_and_si256(_mm256_i32gather_epi32::<1>(pb, oa), byte);
            let p11 = _mm256_and_si256(_mm256_i32gather_epi32::<1>(pb, ob), byte);
            let fx1 = _mm256_sub_epi32(c32, fx);
            let w0 = _mm256_slli_epi32::<5>(_mm256_mullo_epi32(fx1, vfy1));
            let w1v = _mm256_slli_epi32::<5>(_mm256_mullo_epi32(fx, vfy1));
            let w2 = _mm256_slli_epi32::<5>(_mm256_mullo_epi32(fx1, vfy));
            let w3 = _mm256_slli_epi32::<5>(_mm256_mullo_epi32(fx, vfy));
            let v = _mm256_add_epi32(
                _mm256_add_epi32(_mm256_mullo_epi32(p00, w0), _mm256_mullo_epi32(p01, w1v)),
                _mm256_add_epi32(_mm256_mullo_epi32(p10, w2), _mm256_mullo_epi32(p11, w3)),
            );
            let v = _mm256_srai_epi32::<COEF_BITS>(_mm256_add_epi32(v, half));
            let mut lanes = [0i32; 8];
            _mm256_storeu_si256(lanes.as_mut_ptr() as *mut __m256i, v);
            for (d, &l) in dst[j..j + 8].iter_mut().zip(&lanes) {
                *d = l.clamp(0, 255) as u8;
            }
            j += 8;
        }
        for jj in full..n {
            dst[jj] = remap_px(
                plane, stride, channel, step, w1, ya, yb, fy, row[jj], weights,
            );
        }
    }
}

/// One output pixel of remap() at the clamped rows ya / yb (the AVX2 path's fallback).
#[allow(clippy::too_many_arguments, dead_code)]
#[inline]
fn remap_px(
    plane: &[u8],
    stride: usize,
    channel: usize,
    step: usize,
    w1: i32,
    ya: usize,
    yb: usize,
    fy: i32,
    m: f32,
    weights: &[[i32; 4]; 1024],
) -> u8 {
    let xx = (m * TAB_SIZE as f32).round_ties_even() as i32;
    let (x0, fx) = (xx >> TAB_BITS, xx & (TAB_SIZE - 1));
    let w = &weights[(fy * TAB_SIZE + fx) as usize];
    let (xa, xb) = (x0.clamp(0, w1) as usize, (x0 + 1).clamp(0, w1) as usize);
    let px = |x: usize, y: usize| plane[y * stride + x * step + channel] as i32;
    let v = px(xa, ya) * w[0] + px(xb, ya) * w[1] + px(xa, yb) * w[2] + px(xb, yb) * w[3];
    ((v + (1 << (COEF_BITS - 1))) >> COEF_BITS).clamp(0, 255) as u8
}

/// cv2.resize INTER_AREA's per-axis table (computeResizeAreaTab): (dst index, src index, weight).
fn area_tab_into(
    ssize: usize,
    dsize: usize,
    tab: &mut Vec<(usize, usize, f32)>,
    dims: &mut (usize, usize),
) {
    if *dims == (ssize, dsize) && !tab.is_empty() {
        return;
    }
    tab.clear();
    let scale = 1. / (dsize as f64 / ssize as f64);
    for dx in 0..dsize {
        let fsx1 = dx as f64 * scale;
        let fsx2 = fsx1 + scale;
        let cell = scale.min(ssize as f64 - fsx1);
        let mut sx1 = fsx1.ceil() as i64;
        let sx2 = (fsx2.floor() as i64).min(ssize as i64 - 1);
        sx1 = sx1.min(sx2);
        if sx1 as f64 - fsx1 > 1e-3 {
            tab.push((dx, (sx1 - 1) as usize, ((sx1 as f64 - fsx1) / cell) as f32));
        }
        for sx in sx1..sx2 {
            tab.push((dx, sx as usize, (1. / cell) as f32));
        }
        if fsx2 - sx2 as f64 > 1e-3 {
            tab.push((
                dx,
                sx2 as usize,
                ((fsx2 - sx2 as f64).min(1.).min(cell) / cell) as f32,
            ));
        }
    }
    *dims = (ssize, dsize);
}

#[allow(clippy::too_many_arguments)]
fn resize_rows_into(
    src: &[u8],
    src_rows: usize,
    width: usize,
    dst_rows: usize,
    area_tab: &[(usize, usize, f32)],
    sum: &mut Vec<f32>,
    out: &mut Vec<u8>,
) {
    out.resize(dst_rows * width, 0);
    if src_rows == dst_rows {
        out.copy_from_slice(&src[..dst_rows * width]);
    } else if src_rows > dst_rows {
        sum.resize(width, 0f32);
        let mut prev: Option<usize> = None;
        for &(dy, sy, beta) in area_tab {
            let row = &src[sy * width..(sy + 1) * width];
            if prev != Some(dy) {
                if let Some(p) = prev {
                    for (o, s) in out[p * width..(p + 1) * width].iter_mut().zip(sum.iter()) {
                        *o = s.round_ties_even().clamp(0., 255.) as u8;
                    }
                }
                for (s, &v) in sum.iter_mut().zip(row) {
                    *s = beta * v as f32;
                }
                prev = Some(dy);
            } else {
                for (s, &v) in sum.iter_mut().zip(row) {
                    *s += beta * v as f32;
                }
            }
        }
        if let Some(p) = prev {
            for (o, s) in out[p * width..(p + 1) * width].iter_mut().zip(sum.iter()) {
                *o = s.round_ties_even().clamp(0., 255.) as u8;
            }
        }
    } else {
        let scale = 1. / (dst_rows as f64 / src_rows as f64);
        for dy in 0..dst_rows {
            let mut fy = ((dy as f64 + 0.5) * scale - 0.5) as f32;
            let mut sy = fy.floor() as i64;
            fy -= sy as f32;
            if sy < 0 {
                fy = 0.;
                sy = 0;
            }
            if sy >= src_rows as i64 - 1 {
                fy = 0.;
                sy = src_rows as i64 - 1;
            }
            let b0 = ((1. - fy) * 2048.).round_ties_even() as i32;
            let b1 = (fy * 2048.).round_ties_even() as i32;
            let s0 = &src[sy as usize * width..(sy as usize + 1) * width];
            let s1 = &src[((sy + 1) as usize).min(src_rows - 1) * width..][..width];
            for x in 0..width {
                let (a, b) = ((s0[x] as i32) << 11, (s1[x] as i32) << 11);
                let v = (((b0 * (a >> 4)) >> 16) + ((b1 * (b >> 4)) >> 16) + 2) >> 2;
                out[dy * width + x] = v.clamp(0, 255) as u8;
            }
        }
    }
}

/// Row resize of an (src_rows, width) 8-bit image to `dst_rows` rows (column count unchanged), as cv2.resize with
/// INTER_AREA when shrinking and INTER_LINEAR otherwise (equal sizes: a copy).
#[allow(dead_code)]
pub fn resize_rows(src: &[u8], src_rows: usize, width: usize, dst_rows: usize) -> Vec<u8> {
    let mut tab = Vec::new();
    let mut dims = (0, 0);
    if src_rows > dst_rows {
        area_tab_into(src_rows, dst_rows, &mut tab, &mut dims);
    }
    let mut sum = Vec::new();
    let mut out = Vec::new();
    resize_rows_into(src, src_rows, width, dst_rows, &tab, &mut sum, &mut out);
    out
}

/// Wall time of the extraction stages of one strip, in nanoseconds (added to `st`).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Stages {
    /// rows(): projecting the line at the 776 distances and the per-row interp.
    pub rows: u64,
    /// maps(): the per-row edge projections and the float32 column maps (luma and chroma).
    pub maps: u64,
    /// The luma and CbCr remaps (the backend's work).
    pub remap: u64,
    /// The 4:1 column mean, the row resize and the float32 (mirrored) output.
    pub reduce: u64,
    /// Source rows sampled (strip height before the resize).
    pub src_rows: u64,
    /// Strips whose rows / maps came from the MapCache.
    pub cache_hits: u64,
}

/// The last rows()/maps() result of one side, reused while its inputs are bit-identical: the lane line's x / y / z,
/// the projection matrix (calibration rpy and intrinsics), the frame height and the strip shape (the distances are a
/// constant). Any change in any of these bits is a miss and replaces the entry. STRIPNET_MAP_CACHE=1 turns it on.
#[derive(Default)]
pub struct MapCache {
    key: Vec<u64>,
    scratch: Vec<u64>,
    maps: Option<Maps>,
    filled: bool,
}

pub fn map_cache_enabled() -> bool {
    static C: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *C.get_or_init(|| std::env::var("STRIPNET_MAP_CACHE").as_deref() == Ok("1"))
}

fn cache_key(line: &LineF64, m: &Mat3, height: usize, shape: StripShape, key: &mut Vec<u64>) {
    key.clear();
    key.extend([
        height as u64,
        shape.half_m.to_bits(),
        shape.cols as u64,
        shape.rows as u64,
    ]);
    key.extend(m.iter().flatten().map(|v| v.to_bits()));
    for v in [&line.x, &line.y, &line.z] {
        key.push(v.len() as u64);
        key.extend(v.iter().map(|x| x.to_bits()));
    }
}

impl Stages {
    pub fn add(&mut self, o: &Stages) {
        self.rows += o.rows;
        self.maps += o.maps;
        self.remap += o.remap;
        self.reduce += o.reduce;
        self.src_rows += o.src_rows;
        self.cache_hits += o.cache_hits;
    }
}

fn ns(t: std::time::Instant) -> u64 {
    t.elapsed().as_nanos() as u64
}

/// Scratch-reusing entry point: writes the extracted strip into `out` and returns `true` on success,
/// performing zero heap allocations after warmup.
#[allow(clippy::too_many_arguments)]
pub fn extract_cached_into(
    frame: &Nv12,
    line: &LineF64,
    m: &Mat3,
    shape: StripShape,
    mirror: bool,
    dist: &[f64],
    st: &mut Stages,
    cache: Option<&mut MapCache>,
    scratch: &mut StripScratch,
    out: &mut Vec<f32>,
) -> bool {
    if let Some(c) = cache {
        let t = std::time::Instant::now();
        let mut key = std::mem::take(&mut c.scratch);
        cache_key(line, m, frame.height, shape, &mut key);
        let hit = c.filled && key == c.key;
        if hit {
            st.cache_hits += 1;
            st.maps += ns(t);
        } else {
            let ok = rows_into(
                line,
                m,
                frame.height,
                dist,
                &mut scratch.v,
                &mut scratch.vr,
                &mut scratch.dr,
                &mut scratch.rows_buf,
            );
            st.rows += ns(t);
            let t = std::time::Instant::now();
            if ok {
                let target = c.maps.get_or_insert_with(Maps::default);
                maps_into(
                    &scratch.rows_buf,
                    m,
                    shape.half_m,
                    shape.cols,
                    &mut scratch.t,
                    target,
                );
            } else {
                c.maps = None;
            }
            c.filled = true;
            st.maps += ns(t);
        }
        c.scratch = std::mem::replace(&mut c.key, key);
        let Some(g) = c.maps.as_ref() else {
            return false;
        };
        sample_timed_into(frame, g, shape, mirror, remap_rule(), st, scratch, out);
        return true;
    }
    let t = std::time::Instant::now();
    let ok = rows_into(
        line,
        m,
        frame.height,
        dist,
        &mut scratch.v,
        &mut scratch.vr,
        &mut scratch.dr,
        &mut scratch.rows_buf,
    );
    st.rows += ns(t);
    if !ok {
        return false;
    }
    let t = std::time::Instant::now();
    maps_into(
        &scratch.rows_buf,
        m,
        shape.half_m,
        shape.cols,
        &mut scratch.t,
        &mut scratch.maps_buf,
    );
    st.maps += ns(t);
    sample_maps_buf_into(frame, shape, mirror, remap_rule(), st, scratch, out);
    true
}

#[allow(clippy::too_many_arguments, dead_code)]
pub fn extract_cached(
    frame: &Nv12,
    line: &LineF64,
    m: &Mat3,
    shape: StripShape,
    mirror: bool,
    dist: &[f64],
    st: &mut Stages,
    cache: Option<&mut MapCache>,
) -> Option<Vec<f32>> {
    let mut scratch = StripScratch::default();
    let mut out = Vec::new();
    extract_cached_into(
        frame,
        line,
        m,
        shape,
        mirror,
        dist,
        st,
        cache,
        &mut scratch,
        &mut out,
    )
    .then_some(out)
}

/// Which OpenCV remap the Python path meets: the generic 8-bit fixed-point one (x86 / M8 cv2), or KleidiCV's float
/// remap (the device's cv2 4.13 + KleidiCV 0.7.0 HAL takes 1- and 2-channel 8-bit INTER_LINEAR maps).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RemapRule {
    OpenCv,
    /// `fused`: vmlaq_f32 compiled to a fused multiply-add (GCC/clang contract it on AArch64), else mul then add.
    KleidiCv {
        fused: bool,
    },
}

/// The rule for this build: KleidiCV (fused) on aarch64, the OpenCV one elsewhere; STRIPNET_REMAP=opencv|kleidicv|kleidicv-unfused
/// overrides it (replays on M8).
pub fn remap_rule() -> RemapRule {
    static RULE: std::sync::OnceLock<RemapRule> = std::sync::OnceLock::new();
    *RULE.get_or_init(|| match std::env::var("STRIPNET_REMAP").as_deref() {
        Ok("opencv") => RemapRule::OpenCv,
        Ok("kleidicv") => RemapRule::KleidiCv { fused: true },
        Ok("kleidicv-unfused") => RemapRule::KleidiCv { fused: false },
        _ if cfg!(target_arch = "aarch64") => RemapRule::KleidiCv { fused: true },
        _ => RemapRule::OpenCv,
    })
}

/// Whether the remaps use SIMD: NEON for the KleidiCV rule (aarch64), AVX2 for the OpenCV rule (x86_64, when the CPU
/// has it). Both are bit-identical to the scalar forms (tests `neon_matches_scalar`, `avx2_matches_scalar`).
/// STRIPNET_SIMD=0|1; unset: the build default (`SIMD_DEFAULT`).
pub fn simd() -> bool {
    static S: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *S.get_or_init(|| match std::env::var("STRIPNET_SIMD").as_deref() {
        Ok("0") => false,
        Ok("1") => true,
        _ => SIMD_DEFAULT && std::env::var_os("STRIPNET_SCALAR").is_none(),
    })
}

/// On everywhere: bit-identical, and the remap stage drops 3.4 -> 1.6 ms on M8 (AVX2), 23.0 -> 17.4 ms on the device
/// (NEON) in the 2026-11-21 combo bench.
pub const SIMD_DEFAULT: bool = true;

/// KleidiCV remap_f32 (u8, INTER_LINEAR, BORDER_REPLICATE) of an image with `outs.len()` interleaved channels (1 or 2;
/// one set of coordinates for all of them, as KleidiCV's 2-channel path): x0 = min(floor(x) saturated to u32, xmax),
/// x1 = x0 + 1 only when x >= 0 and x0 < xmax; frac = x - floor(x); pixels as f32; line0 = a + (b - a) * xfrac,
/// line1 likewise, result = line0 + (line1 - line0) * yfrac, rounded to nearest with ties away (vcvtaq_u32_f32).
/// aarch64: NEON for 4 pixels at a time (`remap_kleidi_neon`), bit-identical to this scalar form (test `neon_matches_scalar`).
#[allow(clippy::too_many_arguments, dead_code)]
fn remap_kleidi(
    plane: &[u8],
    width: usize,
    height: usize,
    stride: usize,
    mx: &[f32],
    my_row: &[f32],
    n: usize,
    fused: bool,
    outs: &mut [&mut [u8]],
) {
    #[cfg(target_arch = "aarch64")]
    if simd() {
        // SAFETY: NEON is part of the aarch64 baseline; all indices are bounds-checked inside.
        unsafe { remap_kleidi_neon(plane, width, height, stride, mx, my_row, n, fused, outs) };
        return;
    }
    remap_kleidi_scalar(plane, width, height, stride, mx, my_row, n, fused, outs, 0)
}

#[inline(always)]
fn lerp(a: f32, b: f32, t: f32, fused: bool) -> f32 {
    if fused {
        (b - a).mul_add(t, a)
    } else {
        a + (b - a) * t
    }
}

/// Columns `from..n` of every row (the NEON path's tail), with 1D fast path when `yfrac == 0.0`.
#[allow(clippy::too_many_arguments, dead_code)]
fn remap_kleidi_scalar(
    plane: &[u8],
    width: usize,
    height: usize,
    stride: usize,
    mx: &[f32],
    my_row: &[f32],
    n: usize,
    fused: bool,
    outs: &mut [&mut [u8]],
    from: usize,
) {
    let (xmax, ymax) = (width as u32 - 1, height as u32 - 1);
    let step = outs.len();
    for (r, &yf) in my_row.iter().enumerate() {
        let y0 = (yf.floor() as u32).min(ymax);
        let yfrac = yf - yf.floor();
        let row0 = &plane[y0 as usize * stride..];
        let mrow = &mx[r * n..(r + 1) * n];
        if yfrac == 0.0 {
            for j in from..n {
                let xf = mrow[j];
                let x0 = (xf.floor() as u32).min(xmax);
                let x1 = if xf >= 0. && x0 < xmax { x0 + 1 } else { x0 };
                let xfrac = xf - xf.floor();
                let (a0, a1) = (x0 as usize * step, x1 as usize * step);
                for (c, out) in outs.iter_mut().enumerate() {
                    let line0 = lerp(row0[a0 + c] as f32, row0[a1 + c] as f32, xfrac, fused);
                    out[r * n + j] = line0.round() as u32 as u8;
                }
            }
        } else {
            let y1 = if yf >= 0. && y0 < ymax { y0 + 1 } else { y0 };
            let row1 = &plane[y1 as usize * stride..];
            for j in from..n {
                let xf = mrow[j];
                let x0 = (xf.floor() as u32).min(xmax);
                let x1 = if xf >= 0. && x0 < xmax { x0 + 1 } else { x0 };
                let xfrac = xf - xf.floor();
                let (a0, a1) = (x0 as usize * step, x1 as usize * step);
                for (c, out) in outs.iter_mut().enumerate() {
                    let line0 = lerp(row0[a0 + c] as f32, row0[a1 + c] as f32, xfrac, fused);
                    let line1 = lerp(row1[a0 + c] as f32, row1[a1 + c] as f32, xfrac, fused);
                    out[r * n + j] = lerp(line0, line1, yfrac, fused).round() as u32 as u8;
                }
            }
        }
    }
}

#[cfg(target_arch = "aarch64")]
mod neon_kleidi {
    use std::arch::aarch64::*;

    #[inline(always)]
    unsafe fn mla<const FUSED: bool>(
        a: float32x4_t,
        b: float32x4_t,
        t: float32x4_t,
    ) -> float32x4_t {
        let d = vsubq_f32(b, a);
        if FUSED {
            vfmaq_f32(a, d, t)
        } else {
            vaddq_f32(a, vmulq_f32(d, t))
        }
    }

    #[inline(always)]
    unsafe fn u8x4_word_to_f32x4(word: u32) -> float32x4_t {
        let bytes = vreinterpret_u8_u32(vdup_n_u32(word));
        let u16s = vget_low_u16(vmovl_u8(bytes));
        vcvtq_f32_u32(vmovl_u16(u16s))
    }

    /// Deinterleaves 8 bytes `[a0, b0, a1, b1, a2, b2, a3, b3]` into two `float32x4_t` vectors.
    #[inline(always)]
    unsafe fn u8x8_deinterleave_to_f32x4(bytes: uint8x8_t) -> (float32x4_t, float32x4_t) {
        let u16s = vmovl_u8(bytes);
        let a16 = vget_low_u16(vuzp1q_u16(u16s, u16s));
        let b16 = vget_low_u16(vuzp2q_u16(u16s, u16s));
        (vcvtq_f32_u32(vmovl_u16(a16)), vcvtq_f32_u32(vmovl_u16(b16)))
    }

    /// Loads 4 pairs `(row[x0], row[x1])` for 1-channel plane without stack round-trips.
    #[inline(always)]
    unsafe fn load_ch1_pair(
        row: *const u8,
        x0: uint32x4_t,
        x1: uint32x4_t,
        all_inside: bool,
    ) -> (float32x4_t, float32x4_t) {
        let i0 = vgetq_lane_u32::<0>(x0) as usize;
        let i1 = vgetq_lane_u32::<1>(x0) as usize;
        let i2 = vgetq_lane_u32::<2>(x0) as usize;
        let i3 = vgetq_lane_u32::<3>(x0) as usize;
        if all_inside {
            let p0 = std::ptr::read_unaligned(row.add(i0) as *const u16) as u64;
            let p1 = std::ptr::read_unaligned(row.add(i1) as *const u16) as u64;
            let p2 = std::ptr::read_unaligned(row.add(i2) as *const u16) as u64;
            let p3 = std::ptr::read_unaligned(row.add(i3) as *const u16) as u64;
            let packed = p0 | (p1 << 16) | (p2 << 32) | (p3 << 48);
            u8x8_deinterleave_to_f32x4(vreinterpret_u8_u64(vcreate_u64(packed)))
        } else {
            let j0 = vgetq_lane_u32::<0>(x1) as usize;
            let j1 = vgetq_lane_u32::<1>(x1) as usize;
            let j2 = vgetq_lane_u32::<2>(x1) as usize;
            let j3 = vgetq_lane_u32::<3>(x1) as usize;
            let w0 = u32::from_ne_bytes([*row.add(i0), *row.add(i1), *row.add(i2), *row.add(i3)]);
            let w1 = u32::from_ne_bytes([*row.add(j0), *row.add(j1), *row.add(j2), *row.add(j3)]);
            (u8x4_word_to_f32x4(w0), u8x4_word_to_f32x4(w1))
        }
    }

    /// Loads 4 interleaved `[Cb, Cr]` quads at `(x0, x1)` in a single pass without stack round-trips.
    /// Returns `((cb0, cb1), (cr0, cr1))`.
    #[inline(always)]
    unsafe fn load_ch2_pair(
        row: *const u8,
        x0: uint32x4_t,
        x1: uint32x4_t,
        all_inside: bool,
    ) -> ((float32x4_t, float32x4_t), (float32x4_t, float32x4_t)) {
        let i0 = vgetq_lane_u32::<0>(x0) as usize * 2;
        let i1 = vgetq_lane_u32::<1>(x0) as usize * 2;
        let i2 = vgetq_lane_u32::<2>(x0) as usize * 2;
        let i3 = vgetq_lane_u32::<3>(x0) as usize * 2;
        if all_inside {
            let w0 = std::ptr::read_unaligned(row.add(i0) as *const u32) as u64;
            let w1 = std::ptr::read_unaligned(row.add(i1) as *const u32) as u64;
            let w2 = std::ptr::read_unaligned(row.add(i2) as *const u32) as u64;
            let w3 = std::ptr::read_unaligned(row.add(i3) as *const u32) as u64;
            let v = vreinterpretq_u8_u64(vcombine_u64(
                vcreate_u64(w0 | (w1 << 32)),
                vcreate_u64(w2 | (w3 << 32)),
            ));
            let cbs = vget_low_u8(vuzp1q_u8(v, v));
            let crs = vget_low_u8(vuzp2q_u8(v, v));
            (
                u8x8_deinterleave_to_f32x4(cbs),
                u8x8_deinterleave_to_f32x4(crs),
            )
        } else {
            let j0 = vgetq_lane_u32::<0>(x1) as usize * 2;
            let j1 = vgetq_lane_u32::<1>(x1) as usize * 2;
            let j2 = vgetq_lane_u32::<2>(x1) as usize * 2;
            let j3 = vgetq_lane_u32::<3>(x1) as usize * 2;
            let p0 = std::ptr::read_unaligned(row.add(i0) as *const u16) as u64
                | ((std::ptr::read_unaligned(row.add(i1) as *const u16) as u64) << 16)
                | ((std::ptr::read_unaligned(row.add(i2) as *const u16) as u64) << 32)
                | ((std::ptr::read_unaligned(row.add(i3) as *const u16) as u64) << 48);
            let p1 = std::ptr::read_unaligned(row.add(j0) as *const u16) as u64
                | ((std::ptr::read_unaligned(row.add(j1) as *const u16) as u64) << 16)
                | ((std::ptr::read_unaligned(row.add(j2) as *const u16) as u64) << 32)
                | ((std::ptr::read_unaligned(row.add(j3) as *const u16) as u64) << 48);
            let (cb0, cr0) = u8x8_deinterleave_to_f32x4(vreinterpret_u8_u64(vcreate_u64(p0)));
            let (cb1, cr1) = u8x8_deinterleave_to_f32x4(vreinterpret_u8_u64(vcreate_u64(p1)));
            ((cb0, cb1), (cr0, cr1))
        }
    }

    #[inline(always)]
    unsafe fn store_u32x4_as_u8x4(dst: *mut u8, v: uint32x4_t) {
        let v16 = vqmovn_u32(v);
        let v8 = vqmovn_u16(vcombine_u16(v16, v16));
        let word = vget_lane_u32::<0>(vreinterpret_u32_u8(v8));
        std::ptr::write_unaligned(dst as *mut u32, word);
    }

    #[allow(clippy::too_many_arguments)]
    unsafe fn remap_full_impl<const FUSED: bool>(
        plane: &[u8],
        width: usize,
        height: usize,
        stride: usize,
        mx: &[f32],
        my_row: &[f32],
        n: usize,
        outs: &mut [&mut [u8]],
    ) {
        let step = outs.len();
        assert!(width >= 1 && height >= 1 && (step == 1 || step == 2));
        assert!(stride >= width * step);
        assert!(plane.len() >= (height - 1) * stride + width * step);
        assert!(mx.len() >= my_row.len() * n);
        for out in outs.iter() {
            assert!(out.len() >= my_row.len() * n);
        }
        let (xmax, ymax) = (width as u32 - 1, height as u32 - 1);
        let vxmax = vdupq_n_u32(xmax);
        let zero = vdupq_n_f32(0.);
        let full = n / 4 * 4;
        for (r, &yf) in my_row.iter().enumerate() {
            let y0 = (yf.floor() as u32).min(ymax);
            let yfrac = yf - yf.floor();
            let row0 = plane.as_ptr().add(y0 as usize * stride);
            let mrow = mx.as_ptr().add(r * n);
            let row_off = r * n;
            if step == 1 {
                let dst0 = outs[0].as_mut_ptr().add(row_off);
                if yfrac == 0.0 {
                    let mut j = 0;
                    while j < full {
                        let xf = vld1q_f32(mrow.add(j));
                        let x0 = vminq_u32(vcvtmq_u32_f32(xf), vxmax);
                        let inside = vandq_u32(vcgeq_f32(xf, zero), vcltq_u32(x0, vxmax));
                        let x1 = vsubq_u32(x0, inside);
                        let xfrac = vsubq_f32(xf, vrndmq_f32(xf));
                        let all_inside = vminvq_u32(inside) != 0;
                        let (a0, b0) = load_ch1_pair(row0, x0, x1, all_inside);
                        let v = vcvtaq_u32_f32(mla::<FUSED>(a0, b0, xfrac));
                        store_u32x4_as_u8x4(dst0.add(j), v);
                        j += 4;
                    }
                } else {
                    let y1 = if yf >= 0. && y0 < ymax { y0 + 1 } else { y0 };
                    let row1 = plane.as_ptr().add(y1 as usize * stride);
                    let vyfrac = vdupq_n_f32(yfrac);
                    let mut j = 0;
                    while j < full {
                        let xf = vld1q_f32(mrow.add(j));
                        let x0 = vminq_u32(vcvtmq_u32_f32(xf), vxmax);
                        let inside = vandq_u32(vcgeq_f32(xf, zero), vcltq_u32(x0, vxmax));
                        let x1 = vsubq_u32(x0, inside);
                        let xfrac = vsubq_f32(xf, vrndmq_f32(xf));
                        let all_inside = vminvq_u32(inside) != 0;
                        let (a0, b0) = load_ch1_pair(row0, x0, x1, all_inside);
                        let (a1, b1) = load_ch1_pair(row1, x0, x1, all_inside);
                        let line0 = mla::<FUSED>(a0, b0, xfrac);
                        let line1 = mla::<FUSED>(a1, b1, xfrac);
                        let v = vcvtaq_u32_f32(mla::<FUSED>(line0, line1, vyfrac));
                        store_u32x4_as_u8x4(dst0.add(j), v);
                        j += 4;
                    }
                }
            } else {
                let (dst_cb, dst_cr) = (
                    outs[0].as_mut_ptr().add(row_off),
                    outs[1].as_mut_ptr().add(row_off),
                );
                if yfrac == 0.0 {
                    let mut j = 0;
                    while j < full {
                        let xf = vld1q_f32(mrow.add(j));
                        let x0 = vminq_u32(vcvtmq_u32_f32(xf), vxmax);
                        let inside = vandq_u32(vcgeq_f32(xf, zero), vcltq_u32(x0, vxmax));
                        let x1 = vsubq_u32(x0, inside);
                        let xfrac = vsubq_f32(xf, vrndmq_f32(xf));
                        let all_inside = vminvq_u32(inside) != 0;
                        let ((cb0, cb1), (cr0, cr1)) = load_ch2_pair(row0, x0, x1, all_inside);
                        let v_cb = vcvtaq_u32_f32(mla::<FUSED>(cb0, cb1, xfrac));
                        let v_cr = vcvtaq_u32_f32(mla::<FUSED>(cr0, cr1, xfrac));
                        store_u32x4_as_u8x4(dst_cb.add(j), v_cb);
                        store_u32x4_as_u8x4(dst_cr.add(j), v_cr);
                        j += 4;
                    }
                } else {
                    let y1 = if yf >= 0. && y0 < ymax { y0 + 1 } else { y0 };
                    let row1 = plane.as_ptr().add(y1 as usize * stride);
                    let vyfrac = vdupq_n_f32(yfrac);
                    let mut j = 0;
                    while j < full {
                        let xf = vld1q_f32(mrow.add(j));
                        let x0 = vminq_u32(vcvtmq_u32_f32(xf), vxmax);
                        let inside = vandq_u32(vcgeq_f32(xf, zero), vcltq_u32(x0, vxmax));
                        let x1 = vsubq_u32(x0, inside);
                        let xfrac = vsubq_f32(xf, vrndmq_f32(xf));
                        let all_inside = vminvq_u32(inside) != 0;
                        let ((cb00, cb01), (cr00, cr01)) = load_ch2_pair(row0, x0, x1, all_inside);
                        let ((cb10, cb11), (cr10, cr11)) = load_ch2_pair(row1, x0, x1, all_inside);
                        let cb_l0 = mla::<FUSED>(cb00, cb01, xfrac);
                        let cb_l1 = mla::<FUSED>(cb10, cb11, xfrac);
                        let cr_l0 = mla::<FUSED>(cr00, cr01, xfrac);
                        let cr_l1 = mla::<FUSED>(cr10, cr11, xfrac);
                        let v_cb = vcvtaq_u32_f32(mla::<FUSED>(cb_l0, cb_l1, vyfrac));
                        let v_cr = vcvtaq_u32_f32(mla::<FUSED>(cr_l0, cr_l1, vyfrac));
                        store_u32x4_as_u8x4(dst_cb.add(j), v_cb);
                        store_u32x4_as_u8x4(dst_cr.add(j), v_cr);
                        j += 4;
                    }
                }
            }
        }
        if full < n {
            super::remap_kleidi_scalar(
                plane, width, height, stride, mx, my_row, n, FUSED, outs, full,
            );
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) unsafe fn remap_full(
        plane: &[u8],
        width: usize,
        height: usize,
        stride: usize,
        mx: &[f32],
        my_row: &[f32],
        n: usize,
        fused: bool,
        outs: &mut [&mut [u8]],
    ) {
        if fused {
            remap_full_impl::<true>(plane, width, height, stride, mx, my_row, n, outs);
        } else {
            remap_full_impl::<false>(plane, width, height, stride, mx, my_row, n, outs);
        }
    }

    /// Y-plane 1D horizontal interpolation (`yfrac == 0.0`) fused with exact 4:1 column box mean.
    #[allow(clippy::too_many_arguments)]
    unsafe fn remap_y_1d_box4_impl<const FUSED: bool>(
        plane: &[u8],
        width: usize,
        height: usize,
        stride: usize,
        mx: &[f32],
        ys: &[i64],
        cols: usize,
        out_boxed: &mut [u8],
    ) {
        let n = cols * 4;
        assert!(width >= 1 && height >= 1 && stride >= width);
        assert!(plane.len() >= (height - 1) * stride + width);
        assert!(mx.len() >= ys.len() * n && out_boxed.len() >= ys.len() * cols);
        let xmax = width as u32 - 1;
        let h1 = height as i64 - 1;
        let vxmax = vdupq_n_u32(xmax);
        let zero = vdupq_n_f32(0.);
        for (r, &y) in ys.iter().enumerate() {
            let y0 = y.clamp(0, h1) as usize;
            let row0 = plane.as_ptr().add(y0 * stride);
            let mrow = mx.as_ptr().add(r * n);
            let dst = out_boxed.as_mut_ptr().add(r * cols);
            for col in 0..cols {
                let xf = vld1q_f32(mrow.add(col * 4));
                let x0 = vminq_u32(vcvtmq_u32_f32(xf), vxmax);
                let inside = vandq_u32(vcgeq_f32(xf, zero), vcltq_u32(x0, vxmax));
                let x1 = vsubq_u32(x0, inside);
                let xfrac = vsubq_f32(xf, vrndmq_f32(xf));
                let all_inside = vminvq_u32(inside) != 0;
                let (a0, b0) = load_ch1_pair(row0, x0, x1, all_inside);
                let v = vcvtaq_u32_f32(mla::<FUSED>(a0, b0, xfrac));
                *dst.add(col) = (vaddvq_u32(v) >> 2) as u8;
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) unsafe fn remap_y_1d_box4(
        plane: &[u8],
        width: usize,
        height: usize,
        stride: usize,
        mx: &[f32],
        ys: &[i64],
        cols: usize,
        fused: bool,
        out_boxed: &mut [u8],
    ) {
        if fused {
            remap_y_1d_box4_impl::<true>(plane, width, height, stride, mx, ys, cols, out_boxed);
        } else {
            remap_y_1d_box4_impl::<false>(plane, width, height, stride, mx, ys, cols, out_boxed);
        }
    }

    /// Interleaved CbCr remap with single-pass pair loading, 1D fast path on even rows (`yfrac == 0.0`),
    /// and fused 4:1 column box mean.
    #[allow(clippy::too_many_arguments)]
    unsafe fn remap_uv_box4_impl<const FUSED: bool>(
        plane: &[u8],
        cw: usize,
        ch: usize,
        stride: usize,
        mx_uv: &[f32],
        my_uv: &[f32],
        cols: usize,
        out_cb: &mut [u8],
        out_cr: &mut [u8],
    ) {
        let n = cols * 4;
        assert!(cw >= 1 && ch >= 1 && stride >= cw * 2);
        assert!(plane.len() >= (ch - 1) * stride + cw * 2);
        assert!(
            mx_uv.len() >= my_uv.len() * n
                && out_cb.len() >= my_uv.len() * cols
                && out_cr.len() >= my_uv.len() * cols
        );
        let (xmax, ymax) = (cw as u32 - 1, ch as u32 - 1);
        let vxmax = vdupq_n_u32(xmax);
        let zero = vdupq_n_f32(0.);
        for (r, &yf) in my_uv.iter().enumerate() {
            let y0 = (yf.floor() as u32).min(ymax);
            let yfrac = yf - yf.floor();
            let row0 = plane.as_ptr().add(y0 as usize * stride);
            let mrow = mx_uv.as_ptr().add(r * n);
            let dst_cb = out_cb.as_mut_ptr().add(r * cols);
            let dst_cr = out_cr.as_mut_ptr().add(r * cols);
            if yfrac == 0.0 {
                for col in 0..cols {
                    let xf = vld1q_f32(mrow.add(col * 4));
                    let x0 = vminq_u32(vcvtmq_u32_f32(xf), vxmax);
                    let inside = vandq_u32(vcgeq_f32(xf, zero), vcltq_u32(x0, vxmax));
                    let x1 = vsubq_u32(x0, inside);
                    let xfrac = vsubq_f32(xf, vrndmq_f32(xf));
                    let all_inside = vminvq_u32(inside) != 0;
                    let ((cb0, cb1), (cr0, cr1)) = load_ch2_pair(row0, x0, x1, all_inside);
                    let v_cb = vcvtaq_u32_f32(mla::<FUSED>(cb0, cb1, xfrac));
                    let v_cr = vcvtaq_u32_f32(mla::<FUSED>(cr0, cr1, xfrac));
                    *dst_cb.add(col) = (vaddvq_u32(v_cb) >> 2) as u8;
                    *dst_cr.add(col) = (vaddvq_u32(v_cr) >> 2) as u8;
                }
            } else {
                let y1 = if yf >= 0. && y0 < ymax { y0 + 1 } else { y0 };
                let row1 = plane.as_ptr().add(y1 as usize * stride);
                let vyfrac = vdupq_n_f32(yfrac);
                for col in 0..cols {
                    let xf = vld1q_f32(mrow.add(col * 4));
                    let x0 = vminq_u32(vcvtmq_u32_f32(xf), vxmax);
                    let inside = vandq_u32(vcgeq_f32(xf, zero), vcltq_u32(x0, vxmax));
                    let x1 = vsubq_u32(x0, inside);
                    let xfrac = vsubq_f32(xf, vrndmq_f32(xf));
                    let all_inside = vminvq_u32(inside) != 0;
                    let ((cb00, cb01), (cr00, cr01)) = load_ch2_pair(row0, x0, x1, all_inside);
                    let ((cb10, cb11), (cr10, cr11)) = load_ch2_pair(row1, x0, x1, all_inside);
                    let cb_l0 = mla::<FUSED>(cb00, cb01, xfrac);
                    let cb_l1 = mla::<FUSED>(cb10, cb11, xfrac);
                    let cr_l0 = mla::<FUSED>(cr00, cr01, xfrac);
                    let cr_l1 = mla::<FUSED>(cr10, cr11, xfrac);
                    let v_cb = vcvtaq_u32_f32(mla::<FUSED>(cb_l0, cb_l1, vyfrac));
                    let v_cr = vcvtaq_u32_f32(mla::<FUSED>(cr_l0, cr_l1, vyfrac));
                    *dst_cb.add(col) = (vaddvq_u32(v_cb) >> 2) as u8;
                    *dst_cr.add(col) = (vaddvq_u32(v_cr) >> 2) as u8;
                }
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) unsafe fn remap_uv_box4(
        plane: &[u8],
        cw: usize,
        ch: usize,
        stride: usize,
        mx_uv: &[f32],
        my_uv: &[f32],
        cols: usize,
        fused: bool,
        out_cb: &mut [u8],
        out_cr: &mut [u8],
    ) {
        if fused {
            remap_uv_box4_impl::<true>(plane, cw, ch, stride, mx_uv, my_uv, cols, out_cb, out_cr);
        } else {
            remap_uv_box4_impl::<false>(plane, cw, ch, stride, mx_uv, my_uv, cols, out_cb, out_cr);
        }
    }
}

#[cfg(target_arch = "aarch64")]
#[allow(clippy::too_many_arguments)]
unsafe fn remap_kleidi_neon(
    plane: &[u8],
    width: usize,
    height: usize,
    stride: usize,
    mx: &[f32],
    my_row: &[f32],
    n: usize,
    fused: bool,
    outs: &mut [&mut [u8]],
) {
    neon_kleidi::remap_full(plane, width, height, stride, mx, my_row, n, fused, outs);
}

#[allow(clippy::too_many_arguments)]
fn remap_kleidi_y_1d_box4_scalar(
    plane: &[u8],
    width: usize,
    height: usize,
    stride: usize,
    mx: &[f32],
    ys: &[i64],
    cols: usize,
    fused: bool,
    out_boxed: &mut [u8],
) {
    let n = cols * SUB;
    let xmax = width as u32 - 1;
    let h1 = height as i64 - 1;
    for (r, &y) in ys.iter().enumerate() {
        let y0 = y.clamp(0, h1) as usize;
        let row0 = &plane[y0 * stride..];
        let mrow = &mx[r * n..(r + 1) * n];
        let dst = &mut out_boxed[r * cols..(r + 1) * cols];
        for (col, d) in dst.iter_mut().enumerate() {
            let base = col * SUB;
            let mut acc = 0u32;
            for k in 0..SUB {
                let xf = mrow[base + k];
                let x0 = (xf.floor() as u32).min(xmax);
                let x1 = if xf >= 0. && x0 < xmax { x0 + 1 } else { x0 };
                let xfrac = xf - xf.floor();
                let v = lerp(
                    row0[x0 as usize] as f32,
                    row0[x1 as usize] as f32,
                    xfrac,
                    fused,
                )
                .round() as u32 as u8;
                acc += v as u32;
            }
            *d = (acc >> 2) as u8;
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn remap_kleidi_y_1d_box4(
    plane: &[u8],
    width: usize,
    height: usize,
    stride: usize,
    mx: &[f32],
    ys: &[i64],
    cols: usize,
    fused: bool,
    out_boxed: &mut [u8],
) {
    #[cfg(target_arch = "aarch64")]
    if simd() {
        // SAFETY: NEON is part of the aarch64 baseline; bounds are asserted inside.
        unsafe {
            neon_kleidi::remap_y_1d_box4(
                plane, width, height, stride, mx, ys, cols, fused, out_boxed,
            )
        };
        return;
    }
    remap_kleidi_y_1d_box4_scalar(plane, width, height, stride, mx, ys, cols, fused, out_boxed);
}

#[allow(clippy::too_many_arguments)]
fn remap_kleidi_uv_box4_scalar(
    plane: &[u8],
    cw: usize,
    ch: usize,
    stride: usize,
    mx_uv: &[f32],
    my_uv: &[f32],
    cols: usize,
    fused: bool,
    out_cb: &mut [u8],
    out_cr: &mut [u8],
) {
    let n = cols * SUB;
    let (xmax, ymax) = (cw as u32 - 1, ch as u32 - 1);
    for (r, &yf) in my_uv.iter().enumerate() {
        let y0 = (yf.floor() as u32).min(ymax);
        let yfrac = yf - yf.floor();
        let row0 = &plane[y0 as usize * stride..];
        let mrow = &mx_uv[r * n..(r + 1) * n];
        let dst_cb = &mut out_cb[r * cols..(r + 1) * cols];
        let dst_cr = &mut out_cr[r * cols..(r + 1) * cols];
        if yfrac == 0.0 {
            for col in 0..cols {
                let base = col * SUB;
                let (mut acc_cb, mut acc_cr) = (0u32, 0u32);
                for k in 0..SUB {
                    let xf = mrow[base + k];
                    let x0 = (xf.floor() as u32).min(xmax);
                    let x1 = if xf >= 0. && x0 < xmax { x0 + 1 } else { x0 };
                    let xfrac = xf - xf.floor();
                    let (a0, a1) = (x0 as usize * 2, x1 as usize * 2);
                    let cb =
                        lerp(row0[a0] as f32, row0[a1] as f32, xfrac, fused).round() as u32 as u8;
                    let cr = lerp(row0[a0 + 1] as f32, row0[a1 + 1] as f32, xfrac, fused).round()
                        as u32 as u8;
                    acc_cb += cb as u32;
                    acc_cr += cr as u32;
                }
                dst_cb[col] = (acc_cb >> 2) as u8;
                dst_cr[col] = (acc_cr >> 2) as u8;
            }
        } else {
            let y1 = if yf >= 0. && y0 < ymax { y0 + 1 } else { y0 };
            let row1 = &plane[y1 as usize * stride..];
            for col in 0..cols {
                let base = col * SUB;
                let (mut acc_cb, mut acc_cr) = (0u32, 0u32);
                for k in 0..SUB {
                    let xf = mrow[base + k];
                    let x0 = (xf.floor() as u32).min(xmax);
                    let x1 = if xf >= 0. && x0 < xmax { x0 + 1 } else { x0 };
                    let xfrac = xf - xf.floor();
                    let (a0, a1) = (x0 as usize * 2, x1 as usize * 2);
                    let cb0 = lerp(row0[a0] as f32, row0[a1] as f32, xfrac, fused);
                    let cb1 = lerp(row1[a0] as f32, row1[a1] as f32, xfrac, fused);
                    let cr0 = lerp(row0[a0 + 1] as f32, row0[a1 + 1] as f32, xfrac, fused);
                    let cr1 = lerp(row1[a0 + 1] as f32, row1[a1 + 1] as f32, xfrac, fused);
                    let cb = lerp(cb0, cb1, yfrac, fused).round() as u32 as u8;
                    let cr = lerp(cr0, cr1, yfrac, fused).round() as u32 as u8;
                    acc_cb += cb as u32;
                    acc_cr += cr as u32;
                }
                dst_cb[col] = (acc_cb >> 2) as u8;
                dst_cr[col] = (acc_cr >> 2) as u8;
            }
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn remap_kleidi_uv_box4(
    plane: &[u8],
    cw: usize,
    ch: usize,
    stride: usize,
    mx_uv: &[f32],
    my_uv: &[f32],
    cols: usize,
    fused: bool,
    out_cb: &mut [u8],
    out_cr: &mut [u8],
) {
    #[cfg(target_arch = "aarch64")]
    if simd() {
        // SAFETY: NEON is part of the aarch64 baseline; bounds are asserted inside.
        unsafe {
            neon_kleidi::remap_uv_box4(
                plane, cw, ch, stride, mx_uv, my_uv, cols, fused, out_cb, out_cr,
            )
        };
        return;
    }
    remap_kleidi_uv_box4_scalar(
        plane, cw, ch, stride, mx_uv, my_uv, cols, fused, out_cb, out_cr,
    );
}

#[inline(always)]
fn remap_opencv_1d_px(row0: &[u8], w1: i32, m: f32) -> u8 {
    let xx = (m * TAB_SIZE as f32).round_ties_even() as i32;
    let (x0, fx) = (xx >> TAB_BITS, xx & (TAB_SIZE - 1));
    let (xa, xb) = (x0.clamp(0, w1) as usize, (x0 + 1).clamp(0, w1) as usize);
    let v = row0[xa] as i32 * (TAB_SIZE - fx) + row0[xb] as i32 * fx;
    ((v + (TAB_SIZE >> 1)) >> TAB_BITS).clamp(0, 255) as u8
}

#[allow(clippy::too_many_arguments)]
fn remap_opencv_y_1d_box4_scalar(
    plane: &[u8],
    width: usize,
    height: usize,
    stride: usize,
    mx: &[f32],
    ys: &[i64],
    cols: usize,
    out_boxed: &mut [u8],
) {
    let n = cols * SUB;
    let (w1, h1) = (width as i32 - 1, height as i64 - 1);
    for (r, &y) in ys.iter().enumerate() {
        let ya = y.clamp(0, h1) as usize;
        let row0 = &plane[ya * stride..];
        let mrow = &mx[r * n..(r + 1) * n];
        let dst = &mut out_boxed[r * cols..(r + 1) * cols];
        for (col, d) in dst.iter_mut().enumerate() {
            let base = col * SUB;
            let acc = remap_opencv_1d_px(row0, w1, mrow[base]) as u32
                + remap_opencv_1d_px(row0, w1, mrow[base + 1]) as u32
                + remap_opencv_1d_px(row0, w1, mrow[base + 2]) as u32
                + remap_opencv_1d_px(row0, w1, mrow[base + 3]) as u32;
            *d = (acc >> 2) as u8;
        }
    }
}

#[cfg(target_arch = "x86_64")]
#[target_feature(enable = "avx2")]
#[allow(clippy::too_many_arguments)]
unsafe fn remap_opencv_y_1d_box4_avx2(
    plane: &[u8],
    width: usize,
    height: usize,
    stride: usize,
    mx: &[f32],
    ys: &[i64],
    cols: usize,
    out_boxed: &mut [u8],
) {
    use std::arch::x86_64::*;
    let n = cols * SUB;
    let (w1, h1) = (width as i32 - 1, height as i64 - 1);
    let pairs = cols / 2;
    let v32 = _mm256_set1_ps(TAB_SIZE as f32);
    let lim = _mm256_set1_ps(1e6);
    let absmask = _mm256_castsi256_ps(_mm256_set1_epi32(0x7fff_ffff));
    let (zero, vw1, one) = (
        _mm256_setzero_si256(),
        _mm256_set1_epi32(w1),
        _mm256_set1_epi32(1),
    );
    let (mask31, c32, byte, half) = (
        _mm256_set1_epi32(TAB_SIZE - 1),
        _mm256_set1_epi32(TAB_SIZE),
        _mm256_set1_epi32(0xff),
        _mm256_set1_epi32(TAB_SIZE >> 1),
    );
    for (r, &y) in ys.iter().enumerate() {
        let ya = y.clamp(0, h1) as usize;
        let ra = ya * stride;
        let row0 = &plane[ra..];
        let mrow = &mx[r * n..(r + 1) * n];
        let dst = &mut out_boxed[r * cols..(r + 1) * cols];
        if ra + w1 as usize + 4 > plane.len() || stride * height > i32::MAX as usize {
            for (col, d) in dst.iter_mut().enumerate() {
                let base = col * SUB;
                let acc = remap_opencv_1d_px(row0, w1, mrow[base]) as u32
                    + remap_opencv_1d_px(row0, w1, mrow[base + 1]) as u32
                    + remap_opencv_1d_px(row0, w1, mrow[base + 2]) as u32
                    + remap_opencv_1d_px(row0, w1, mrow[base + 3]) as u32;
                *d = (acc >> 2) as u8;
            }
            continue;
        }
        let pa = plane.as_ptr().add(ra) as *const i32;
        for p in 0..pairs {
            let col = p * 2;
            let j = col * SUB;
            let m = _mm256_loadu_ps(mrow.as_ptr().add(j));
            let ok =
                _mm256_movemask_ps(_mm256_cmp_ps::<_CMP_LE_OQ>(_mm256_and_ps(m, absmask), lim));
            if ok != 0xff {
                for off in 0..2 {
                    let base = (col + off) * SUB;
                    let acc = remap_opencv_1d_px(row0, w1, mrow[base]) as u32
                        + remap_opencv_1d_px(row0, w1, mrow[base + 1]) as u32
                        + remap_opencv_1d_px(row0, w1, mrow[base + 2]) as u32
                        + remap_opencv_1d_px(row0, w1, mrow[base + 3]) as u32;
                    dst[col + off] = (acc >> 2) as u8;
                }
                continue;
            }
            let xx = _mm256_cvtps_epi32(_mm256_mul_ps(m, v32));
            let x0 = _mm256_srai_epi32::<TAB_BITS>(xx);
            let fx = _mm256_and_si256(xx, mask31);
            let xa = _mm256_min_epi32(_mm256_max_epi32(x0, zero), vw1);
            let xb = _mm256_min_epi32(_mm256_max_epi32(_mm256_add_epi32(x0, one), zero), vw1);
            let p00 = _mm256_and_si256(_mm256_i32gather_epi32::<1>(pa, xa), byte);
            let p01 = _mm256_and_si256(_mm256_i32gather_epi32::<1>(pa, xb), byte);
            let fx1 = _mm256_sub_epi32(c32, fx);
            let v = _mm256_add_epi32(_mm256_mullo_epi32(p00, fx1), _mm256_mullo_epi32(p01, fx));
            let v = _mm256_srai_epi32::<TAB_BITS>(_mm256_add_epi32(v, half));
            let s1 = _mm256_hadd_epi32(v, v);
            let s2 = _mm256_hadd_epi32(s1, s1);
            dst[col] = (_mm256_extract_epi32::<0>(s2) >> 2) as u8;
            dst[col + 1] = (_mm256_extract_epi32::<4>(s2) >> 2) as u8;
        }
        if cols % 2 == 1 {
            let col = cols - 1;
            let base = col * SUB;
            let acc = remap_opencv_1d_px(row0, w1, mrow[base]) as u32
                + remap_opencv_1d_px(row0, w1, mrow[base + 1]) as u32
                + remap_opencv_1d_px(row0, w1, mrow[base + 2]) as u32
                + remap_opencv_1d_px(row0, w1, mrow[base + 3]) as u32;
            dst[col] = (acc >> 2) as u8;
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn remap_opencv_y_1d_box4(
    plane: &[u8],
    width: usize,
    height: usize,
    stride: usize,
    mx: &[f32],
    ys: &[i64],
    cols: usize,
    out_boxed: &mut [u8],
) {
    #[cfg(target_arch = "x86_64")]
    if simd() && std::is_x86_feature_detected!("avx2") {
        // SAFETY: AVX2 is present (checked above); every gather is bounds-checked per row inside.
        unsafe {
            remap_opencv_y_1d_box4_avx2(plane, width, height, stride, mx, ys, cols, out_boxed)
        };
        return;
    }
    remap_opencv_y_1d_box4_scalar(plane, width, height, stride, mx, ys, cols, out_boxed);
}

#[allow(clippy::too_many_arguments)]
fn remap_opencv_uv_box4_scalar_row(
    plane: &[u8],
    stride: usize,
    w1: i32,
    ya: usize,
    yb: usize,
    fy: i32,
    mrow: &[f32],
    weights: &[[i32; 4]; 1024],
    dst_cb: &mut [u8],
    dst_cr: &mut [u8],
) {
    let row0 = &plane[ya * stride..];
    if fy == 0 {
        for col in 0..dst_cb.len() {
            let base = col * SUB;
            let (mut acc_cb, mut acc_cr) = (0u32, 0u32);
            for k in 0..SUB {
                let xx = (mrow[base + k] * TAB_SIZE as f32).round_ties_even() as i32;
                let (x0, fx) = (xx >> TAB_BITS, xx & (TAB_SIZE - 1));
                let (xa, xb) = (
                    x0.clamp(0, w1) as usize * 2,
                    (x0 + 1).clamp(0, w1) as usize * 2,
                );
                let fx1 = TAB_SIZE - fx;
                let cb = ((row0[xa] as i32 * fx1 + row0[xb] as i32 * fx + (TAB_SIZE >> 1))
                    >> TAB_BITS)
                    .clamp(0, 255) as u8;
                let cr = ((row0[xa + 1] as i32 * fx1 + row0[xb + 1] as i32 * fx + (TAB_SIZE >> 1))
                    >> TAB_BITS)
                    .clamp(0, 255) as u8;
                acc_cb += cb as u32;
                acc_cr += cr as u32;
            }
            dst_cb[col] = (acc_cb >> 2) as u8;
            dst_cr[col] = (acc_cr >> 2) as u8;
        }
    } else {
        let row1 = &plane[yb * stride..];
        for col in 0..dst_cb.len() {
            let base = col * SUB;
            let (mut acc_cb, mut acc_cr) = (0u32, 0u32);
            for k in 0..SUB {
                let xx = (mrow[base + k] * TAB_SIZE as f32).round_ties_even() as i32;
                let (x0, fx) = (xx >> TAB_BITS, xx & (TAB_SIZE - 1));
                let w = &weights[(fy * TAB_SIZE + fx) as usize];
                let (xa, xb) = (
                    x0.clamp(0, w1) as usize * 2,
                    (x0 + 1).clamp(0, w1) as usize * 2,
                );
                let v_cb = row0[xa] as i32 * w[0]
                    + row0[xb] as i32 * w[1]
                    + row1[xa] as i32 * w[2]
                    + row1[xb] as i32 * w[3];
                let v_cr = row0[xa + 1] as i32 * w[0]
                    + row0[xb + 1] as i32 * w[1]
                    + row1[xa + 1] as i32 * w[2]
                    + row1[xb + 1] as i32 * w[3];
                acc_cb += ((v_cb + (1 << (COEF_BITS - 1))) >> COEF_BITS).clamp(0, 255) as u32;
                acc_cr += ((v_cr + (1 << (COEF_BITS - 1))) >> COEF_BITS).clamp(0, 255) as u32;
            }
            dst_cb[col] = (acc_cb >> 2) as u8;
            dst_cr[col] = (acc_cr >> 2) as u8;
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn remap_opencv_uv_box4_scalar(
    plane: &[u8],
    cw: usize,
    ch: usize,
    stride: usize,
    mx_uv: &[f32],
    my_uv: &[f32],
    cols: usize,
    weights: &[[i32; 4]; 1024],
    out_cb: &mut [u8],
    out_cr: &mut [u8],
) {
    let n = cols * SUB;
    let (w1, h1) = (cw as i32 - 1, ch as i32 - 1);
    for (r, &my) in my_uv.iter().enumerate() {
        let yy = (my * TAB_SIZE as f32).round_ties_even() as i32;
        let (y0, fy) = (yy >> TAB_BITS, yy & (TAB_SIZE - 1));
        let (ya, yb) = (y0.clamp(0, h1) as usize, (y0 + 1).clamp(0, h1) as usize);
        remap_opencv_uv_box4_scalar_row(
            plane,
            stride,
            w1,
            ya,
            yb,
            fy,
            &mx_uv[r * n..(r + 1) * n],
            weights,
            &mut out_cb[r * cols..(r + 1) * cols],
            &mut out_cr[r * cols..(r + 1) * cols],
        );
    }
}

#[cfg(target_arch = "x86_64")]
#[target_feature(enable = "avx2")]
#[allow(clippy::too_many_arguments)]
unsafe fn remap_opencv_uv_box4_avx2(
    plane: &[u8],
    cw: usize,
    ch: usize,
    stride: usize,
    mx_uv: &[f32],
    my_uv: &[f32],
    cols: usize,
    weights: &[[i32; 4]; 1024],
    out_cb: &mut [u8],
    out_cr: &mut [u8],
) {
    use std::arch::x86_64::*;
    let n = cols * SUB;
    let (w1, h1) = (cw as i32 - 1, ch as i32 - 1);
    let pairs = cols / 2;
    let v32 = _mm256_set1_ps(TAB_SIZE as f32);
    let lim = _mm256_set1_ps(1e6);
    let absmask = _mm256_castsi256_ps(_mm256_set1_epi32(0x7fff_ffff));
    let (zero, vw1, one) = (
        _mm256_setzero_si256(),
        _mm256_set1_epi32(w1),
        _mm256_set1_epi32(1),
    );
    let (mask31, c32, byte) = (
        _mm256_set1_epi32(TAB_SIZE - 1),
        _mm256_set1_epi32(TAB_SIZE),
        _mm256_set1_epi32(0xff),
    );
    let half_1d = _mm256_set1_epi32(TAB_SIZE >> 1);
    let half_2d = _mm256_set1_epi32(1 << (COEF_BITS - 1));
    for (r, &my) in my_uv.iter().enumerate() {
        let yy = (my * TAB_SIZE as f32).round_ties_even() as i32;
        let (y0, fy) = (yy >> TAB_BITS, yy & (TAB_SIZE - 1));
        let (ya, yb) = (y0.clamp(0, h1) as usize, (y0 + 1).clamp(0, h1) as usize);
        let (ra, rb) = (ya * stride, yb * stride);
        let mrow = &mx_uv[r * n..(r + 1) * n];
        let dst_cb = &mut out_cb[r * cols..(r + 1) * cols];
        let dst_cr = &mut out_cr[r * cols..(r + 1) * cols];
        let max_r = if fy == 0 { ra } else { ra.max(rb) };
        if max_r + w1 as usize * 2 + 4 > plane.len() || stride * ch > i32::MAX as usize {
            remap_opencv_uv_box4_scalar_row(
                plane, stride, w1, ya, yb, fy, mrow, weights, dst_cb, dst_cr,
            );
            continue;
        }
        let pa = plane.as_ptr().add(ra) as *const i32;
        if fy == 0 {
            for p in 0..pairs {
                let col = p * 2;
                let j = col * SUB;
                let m = _mm256_loadu_ps(mrow.as_ptr().add(j));
                let ok =
                    _mm256_movemask_ps(_mm256_cmp_ps::<_CMP_LE_OQ>(_mm256_and_ps(m, absmask), lim));
                if ok != 0xff {
                    remap_opencv_uv_box4_scalar_row(
                        plane,
                        stride,
                        w1,
                        ya,
                        yb,
                        0,
                        &mrow[j..j + 8],
                        weights,
                        &mut dst_cb[col..col + 2],
                        &mut dst_cr[col..col + 2],
                    );
                    continue;
                }
                let xx = _mm256_cvtps_epi32(_mm256_mul_ps(m, v32));
                let x0 = _mm256_srai_epi32::<TAB_BITS>(xx);
                let fx = _mm256_and_si256(xx, mask31);
                let xa = _mm256_min_epi32(_mm256_max_epi32(x0, zero), vw1);
                let xb = _mm256_min_epi32(_mm256_max_epi32(_mm256_add_epi32(x0, one), zero), vw1);
                let oa = _mm256_slli_epi32::<1>(xa);
                let ob = _mm256_slli_epi32::<1>(xb);
                let g00 = _mm256_i32gather_epi32::<1>(pa, oa);
                let g01 = _mm256_i32gather_epi32::<1>(pa, ob);
                let fx1 = _mm256_sub_epi32(c32, fx);

                let cb0 = _mm256_and_si256(g00, byte);
                let cb1 = _mm256_and_si256(g01, byte);
                let v_cb = _mm256_srai_epi32::<TAB_BITS>(_mm256_add_epi32(
                    _mm256_add_epi32(_mm256_mullo_epi32(cb0, fx1), _mm256_mullo_epi32(cb1, fx)),
                    half_1d,
                ));
                let s1_cb = _mm256_hadd_epi32(v_cb, v_cb);
                let s2_cb = _mm256_hadd_epi32(s1_cb, s1_cb);
                dst_cb[col] = (_mm256_extract_epi32::<0>(s2_cb) >> 2) as u8;
                dst_cb[col + 1] = (_mm256_extract_epi32::<4>(s2_cb) >> 2) as u8;

                let cr0 = _mm256_and_si256(_mm256_srli_epi32::<8>(g00), byte);
                let cr1 = _mm256_and_si256(_mm256_srli_epi32::<8>(g01), byte);
                let v_cr = _mm256_srai_epi32::<TAB_BITS>(_mm256_add_epi32(
                    _mm256_add_epi32(_mm256_mullo_epi32(cr0, fx1), _mm256_mullo_epi32(cr1, fx)),
                    half_1d,
                ));
                let s1_cr = _mm256_hadd_epi32(v_cr, v_cr);
                let s2_cr = _mm256_hadd_epi32(s1_cr, s1_cr);
                dst_cr[col] = (_mm256_extract_epi32::<0>(s2_cr) >> 2) as u8;
                dst_cr[col + 1] = (_mm256_extract_epi32::<4>(s2_cr) >> 2) as u8;
            }
        } else {
            let pb = plane.as_ptr().add(rb) as *const i32;
            let vfy = _mm256_set1_epi32(fy);
            let vfy1 = _mm256_sub_epi32(c32, vfy);
            for p in 0..pairs {
                let col = p * 2;
                let j = col * SUB;
                let m = _mm256_loadu_ps(mrow.as_ptr().add(j));
                let ok =
                    _mm256_movemask_ps(_mm256_cmp_ps::<_CMP_LE_OQ>(_mm256_and_ps(m, absmask), lim));
                if ok != 0xff {
                    remap_opencv_uv_box4_scalar_row(
                        plane,
                        stride,
                        w1,
                        ya,
                        yb,
                        fy,
                        &mrow[j..j + 8],
                        weights,
                        &mut dst_cb[col..col + 2],
                        &mut dst_cr[col..col + 2],
                    );
                    continue;
                }
                let xx = _mm256_cvtps_epi32(_mm256_mul_ps(m, v32));
                let x0 = _mm256_srai_epi32::<TAB_BITS>(xx);
                let fx = _mm256_and_si256(xx, mask31);
                let xa = _mm256_min_epi32(_mm256_max_epi32(x0, zero), vw1);
                let xb = _mm256_min_epi32(_mm256_max_epi32(_mm256_add_epi32(x0, one), zero), vw1);
                let oa = _mm256_slli_epi32::<1>(xa);
                let ob = _mm256_slli_epi32::<1>(xb);
                let g00 = _mm256_i32gather_epi32::<1>(pa, oa);
                let g01 = _mm256_i32gather_epi32::<1>(pa, ob);
                let g10 = _mm256_i32gather_epi32::<1>(pb, oa);
                let g11 = _mm256_i32gather_epi32::<1>(pb, ob);
                let fx1 = _mm256_sub_epi32(c32, fx);
                let w0 = _mm256_slli_epi32::<5>(_mm256_mullo_epi32(fx1, vfy1));
                let w1v = _mm256_slli_epi32::<5>(_mm256_mullo_epi32(fx, vfy1));
                let w2 = _mm256_slli_epi32::<5>(_mm256_mullo_epi32(fx1, vfy));
                let w3 = _mm256_slli_epi32::<5>(_mm256_mullo_epi32(fx, vfy));

                let cb_v = _mm256_add_epi32(
                    _mm256_add_epi32(
                        _mm256_mullo_epi32(_mm256_and_si256(g00, byte), w0),
                        _mm256_mullo_epi32(_mm256_and_si256(g01, byte), w1v),
                    ),
                    _mm256_add_epi32(
                        _mm256_mullo_epi32(_mm256_and_si256(g10, byte), w2),
                        _mm256_mullo_epi32(_mm256_and_si256(g11, byte), w3),
                    ),
                );
                let cb_q = _mm256_srai_epi32::<COEF_BITS>(_mm256_add_epi32(cb_v, half_2d));
                let s1_cb = _mm256_hadd_epi32(cb_q, cb_q);
                let s2_cb = _mm256_hadd_epi32(s1_cb, s1_cb);
                dst_cb[col] = (_mm256_extract_epi32::<0>(s2_cb) >> 2) as u8;
                dst_cb[col + 1] = (_mm256_extract_epi32::<4>(s2_cb) >> 2) as u8;

                let cr_v = _mm256_add_epi32(
                    _mm256_add_epi32(
                        _mm256_mullo_epi32(_mm256_and_si256(_mm256_srli_epi32::<8>(g00), byte), w0),
                        _mm256_mullo_epi32(
                            _mm256_and_si256(_mm256_srli_epi32::<8>(g01), byte),
                            w1v,
                        ),
                    ),
                    _mm256_add_epi32(
                        _mm256_mullo_epi32(_mm256_and_si256(_mm256_srli_epi32::<8>(g10), byte), w2),
                        _mm256_mullo_epi32(_mm256_and_si256(_mm256_srli_epi32::<8>(g11), byte), w3),
                    ),
                );
                let cr_q = _mm256_srai_epi32::<COEF_BITS>(_mm256_add_epi32(cr_v, half_2d));
                let s1_cr = _mm256_hadd_epi32(cr_q, cr_q);
                let s2_cr = _mm256_hadd_epi32(s1_cr, s1_cr);
                dst_cr[col] = (_mm256_extract_epi32::<0>(s2_cr) >> 2) as u8;
                dst_cr[col + 1] = (_mm256_extract_epi32::<4>(s2_cr) >> 2) as u8;
            }
        }
        if cols % 2 == 1 {
            let col = cols - 1;
            let j = col * SUB;
            remap_opencv_uv_box4_scalar_row(
                plane,
                stride,
                w1,
                ya,
                yb,
                fy,
                &mrow[j..j + SUB],
                weights,
                &mut dst_cb[col..col + 1],
                &mut dst_cr[col..col + 1],
            );
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn remap_opencv_uv_box4(
    plane: &[u8],
    cw: usize,
    ch: usize,
    stride: usize,
    mx_uv: &[f32],
    my_uv: &[f32],
    cols: usize,
    weights: &[[i32; 4]; 1024],
    out_cb: &mut [u8],
    out_cr: &mut [u8],
) {
    #[cfg(target_arch = "x86_64")]
    if simd() && std::is_x86_feature_detected!("avx2") {
        // SAFETY: AVX2 is present (checked above); every gather is bounds-checked per row inside.
        unsafe {
            remap_opencv_uv_box4_avx2(
                plane, cw, ch, stride, mx_uv, my_uv, cols, weights, out_cb, out_cr,
            )
        };
        return;
    }
    remap_opencv_uv_box4_scalar(
        plane, cw, ch, stride, mx_uv, my_uv, cols, weights, out_cb, out_cr,
    );
}

fn weights() -> &'static [[i32; 4]; 1024] {
    static W: std::sync::OnceLock<[[i32; 4]; 1024]> = std::sync::OnceLock::new();
    W.get_or_init(remap_weights)
}

#[allow(clippy::too_many_arguments)]
fn sample_core_into(
    frame: &Nv12,
    rows: usize,
    n: usize,
    mx: &[f32],
    mx_uv: &[f32],
    ys: &[i64],
    shape: StripShape,
    mirror: bool,
    rule: RemapRule,
    st: &mut Stages,
    my_uv: &mut Vec<f32>,
    boxed_y: &mut Vec<u8>,
    boxed_cb: &mut Vec<u8>,
    boxed_cr: &mut Vec<u8>,
    area_tab: &mut Vec<(usize, usize, f32)>,
    area_tab_dims: &mut (usize, usize),
    resize_sum: &mut Vec<f32>,
    resized: &mut Vec<u8>,
    out: &mut Vec<f32>,
) {
    let t = std::time::Instant::now();
    let cols = shape.cols;
    assert_eq!(n, cols * SUB);
    my_uv.clear();
    my_uv.reserve(rows.saturating_sub(my_uv.capacity()));
    my_uv.extend(ys.iter().map(|&y| (y as f32) * 0.5));
    let boxed_len = rows * cols;
    boxed_y.resize(boxed_len, 0);
    boxed_cb.resize(boxed_len, 0);
    boxed_cr.resize(boxed_len, 0);
    let (cw, ch) = (frame.width / 2, frame.height / 2);
    match rule {
        RemapRule::OpenCv => {
            let w = weights();
            remap_opencv_y_1d_box4(
                frame.y,
                frame.width,
                frame.height,
                frame.stride,
                mx,
                ys,
                cols,
                boxed_y,
            );
            remap_opencv_uv_box4(
                frame.uv,
                cw,
                ch,
                frame.stride,
                mx_uv,
                my_uv,
                cols,
                w,
                boxed_cb,
                boxed_cr,
            );
        }
        RemapRule::KleidiCv { fused } => {
            remap_kleidi_y_1d_box4(
                frame.y,
                frame.width,
                frame.height,
                frame.stride,
                mx,
                ys,
                cols,
                fused,
                boxed_y,
            );
            remap_kleidi_uv_box4(
                frame.uv,
                cw,
                ch,
                frame.stride,
                mx_uv,
                my_uv,
                cols,
                fused,
                boxed_cb,
                boxed_cr,
            );
        }
    }
    st.remap += ns(t);
    st.src_rows += rows as u64;
    let t = std::time::Instant::now();
    if rows > shape.rows {
        area_tab_into(rows, shape.rows, area_tab, area_tab_dims);
    }
    let plane_out_len = shape.rows * cols;
    out.resize(3 * plane_out_len, 0.0);
    for (c, boxed) in [boxed_y.as_slice(), boxed_cb.as_slice(), boxed_cr.as_slice()]
        .into_iter()
        .enumerate()
    {
        resize_rows_into(boxed, rows, cols, shape.rows, area_tab, resize_sum, resized);
        let dst = &mut out[c * plane_out_len..(c + 1) * plane_out_len];
        for (row_out, row_in) in dst.chunks_exact_mut(cols).zip(resized.chunks_exact(cols)) {
            if mirror {
                for (o, &v) in row_out.iter_mut().zip(row_in.iter().rev()) {
                    *o = v as f32;
                }
            } else {
                for (o, &v) in row_out.iter_mut().zip(row_in) {
                    *o = v as f32;
                }
            }
        }
    }
    st.reduce += ns(t);
}

#[allow(clippy::too_many_arguments)]
fn sample_maps_buf_into(
    frame: &Nv12,
    shape: StripShape,
    mirror: bool,
    rule: RemapRule,
    st: &mut Stages,
    scratch: &mut StripScratch,
    out: &mut Vec<f32>,
) {
    sample_core_into(
        frame,
        scratch.maps_buf.rows,
        scratch.maps_buf.n,
        &scratch.maps_buf.mx,
        &scratch.maps_buf.mx_uv,
        &scratch.maps_buf.ys,
        shape,
        mirror,
        rule,
        st,
        &mut scratch.my_uv,
        &mut scratch.boxed_y,
        &mut scratch.boxed_cb,
        &mut scratch.boxed_cr,
        &mut scratch.area_tab,
        &mut scratch.area_tab_dims,
        &mut scratch.resize_sum,
        &mut scratch.resized,
        out,
    );
}

#[allow(clippy::too_many_arguments)]
pub fn sample_timed_into(
    frame: &Nv12,
    g: &Maps,
    shape: StripShape,
    mirror: bool,
    rule: RemapRule,
    st: &mut Stages,
    scratch: &mut StripScratch,
    out: &mut Vec<f32>,
) {
    sample_core_into(
        frame,
        g.rows,
        g.n,
        &g.mx,
        &g.mx_uv,
        &g.ys,
        shape,
        mirror,
        rule,
        st,
        &mut scratch.my_uv,
        &mut scratch.boxed_y,
        &mut scratch.boxed_cb,
        &mut scratch.boxed_cr,
        &mut scratch.area_tab,
        &mut scratch.area_tab_dims,
        &mut scratch.resize_sum,
        &mut scratch.resized,
        out,
    );
}

#[allow(dead_code)]
pub fn sample_timed(
    frame: &Nv12,
    g: &Maps,
    shape: StripShape,
    mirror: bool,
    rule: RemapRule,
    st: &mut Stages,
) -> Vec<f32> {
    let mut scratch = StripScratch::default();
    let mut out = Vec::new();
    sample_timed_into(frame, g, shape, mirror, rule, st, &mut scratch, &mut out);
    out
}
