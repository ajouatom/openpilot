//! OpenCV primitives supplied by the caller, using its installed OpenCV build.
//! All thresholds, scoring, non-max suppression and temporal decisions live in Rust.
use super::*;

pub type Callback =
    unsafe extern "C" fn(i32, *const i32, *const u8, *const u8, *mut u8, *mut u8) -> i32;

#[derive(Clone, Copy)]
pub struct Cv(pub Callback);
impl Cv {
    // Buffers are borrowed only during the synchronous call. Negative status stops the frame.
    fn run<T, U>(
        &self,
        op: i32,
        p: &[i32],
        a: &[u8],
        b: &[u8],
        out: &mut [T],
        other: &mut [U],
    ) -> Result<usize, ()> {
        let n = unsafe {
            (self.0)(
                op,
                p.as_ptr(),
                a.as_ptr(),
                b.as_ptr(),
                out.as_mut_ptr().cast(),
                other.as_mut_ptr().cast(),
            )
        };
        usize::try_from(n).map_err(|_| ())
    }
    pub fn gray(self, rgb: &[u8], w: i32, h: i32) -> Result<Vec<u8>, ()> {
        let mut out = vec![0; (w * h) as usize];
        self.run(0, &[w, h], rgb, &[], &mut out, &mut [] as &mut [u8])?;
        Ok(out)
    }
    pub fn morph(
        self,
        src: &[u8],
        stride: i32,
        r: Rect,
        top: bool,
        kw: i32,
        kh: i32,
    ) -> Result<Vec<u8>, ()> {
        let mut out = vec![0; r.area() as usize];
        self.run(
            1,
            &[stride, r.x, r.y, r.w, r.h, top as i32, kw, kh],
            src,
            &[],
            &mut out,
            &mut [] as &mut [u8],
        )?;
        Ok(out)
    }
    pub fn contours(self, closed: &[u8], r: Rect, threshold: i32) -> Result<Vec<[f64; 5]>, ()> {
        let mut out = vec![[0.; 5]; 256];
        loop {
            let n = self.run(
                2,
                &[r.w, r.h, threshold, out.len() as i32],
                closed,
                &[],
                &mut out,
                &mut [] as &mut [u8],
            )?;
            if n <= out.len() {
                out.truncate(n);
                return Ok(out);
            }
            if n > closed.len() {
                return Err(());
            }
            out.resize(n, [0.; 5]);
        }
    }
    pub fn components(self, mask: &[u8], r: Rect, labels: &mut [i32]) -> Result<Vec<[f64; 7]>, ()> {
        let count = mask.iter().map(|&x| x as usize).sum::<usize>();
        let mut out = vec![[0.; 7]; count.min(512)];
        if count == 0 {
            return Ok(out);
        }
        loop {
            let n = self.run(
                3,
                &[
                    r.w,
                    r.h,
                    (count < 65535) as i32,
                    (!labels.is_empty()) as i32,
                    out.len() as i32,
                ],
                mask,
                &[],
                &mut out,
                labels,
            )?;
            if n <= out.len() {
                out.truncate(n);
                return Ok(out);
            }
            if n > count {
                return Err(());
            }
            out.resize(n, [0.; 7]);
        }
    }
    pub fn disk(self, gray: &[u8], stride: i32, r: Rect, threshold: i32) -> Result<[f64; 3], ()> {
        let mut out = [0.; 3];
        self.run(
            4,
            &[stride, r.x, r.y, r.w, r.h, threshold],
            gray,
            &[],
            &mut out,
            &mut [] as &mut [u8],
        )?;
        Ok(out)
    }
    pub fn scores(
        self,
        gray: &[u8],
        prev: &[u8],
        stride: i32,
        s: Rect,
        t: Rect,
        mask: Option<Rect>,
    ) -> Result<Vec<f32>, ()> {
        let mut out = vec![0.; ((s.w - t.w + 1) * (s.h - t.h + 1)) as usize];
        let m = mask.unwrap_or_default();
        self.run(
            5,
            &[
                stride,
                s.x,
                s.y,
                s.w,
                s.h,
                t.x,
                t.y,
                t.w,
                t.h,
                m.x - t.x,
                m.y - t.y,
                m.w,
                m.h,
            ],
            gray,
            prev,
            &mut out,
            &mut [] as &mut [u8],
        )?;
        Ok(out)
    }
}
