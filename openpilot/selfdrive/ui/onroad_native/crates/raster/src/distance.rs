//! 굽은 글자에서 경계까지의 거리를 구한다. 외곽선과 그림자가 이 거리 하나로 그려진다.

/// 칸마다 가장 가까운 칠해진 칸까지의 거리(px, 밖이 양수). 반쯤 칠해진 칸은 그만큼 경계를 옮겨 본다.
pub(crate) fn from_coverage(coverage: &[u8], width: usize, height: usize) -> Vec<f32> {
    let nearest = nearest_inked(coverage, width, height);
    nearest
        .iter()
        .enumerate()
        .map(|(at, &source)| {
            if source == NONE {
                return f32::MAX;
            }
            let source = source as usize;
            let dx = (at % width) as f32 - (source % width) as f32;
            let dy = (at / width) as f32 - (source / width) as f32;
            dx.hypot(dy) + 0.5 - coverage[source] as f32 / 255.0
        })
        .collect()
}

const NONE: u32 = u32::MAX;

/// 세로로 먼저, 가로로 다음에 훑는 정확한 거리 변환(Felzenszwalb).
fn nearest_inked(coverage: &[u8], width: usize, height: usize) -> Vec<u32> {
    let mut column = vec![NONE; width * height];
    for x in 0..width {
        let mut last = NONE;
        for y in 0..height {
            if coverage[y * width + x] > 0 {
                last = y as u32;
            }
            column[y * width + x] = last;
        }
        last = NONE;
        for y in (0..height).rev() {
            if coverage[y * width + x] > 0 {
                last = y as u32;
            }
            let above = column[y * width + x];
            if last != NONE && (above == NONE || last - (y as u32) < y as u32 - above) {
                column[y * width + x] = last;
            }
        }
    }
    let mut out = vec![NONE; width * height];
    let mut parabola = Envelope { centers: Vec::with_capacity(width), starts: Vec::with_capacity(width) };
    for y in 0..height {
        let row = &column[y * width..][..width];
        parabola.build(row, y);
        parabola.fill(row, width, &mut out[y * width..][..width]);
    }
    out
}

/// 한 줄에서 칸마다 가장 낮은 포물선을 찾는다.
struct Envelope {
    centers: Vec<usize>,
    starts: Vec<f32>,
}

impl Envelope {
    fn build(&mut self, row: &[u32], y: usize) {
        self.centers.clear();
        self.starts.clear();
        let height = |x: usize| {
            let dy = row[x] as f32 - y as f32;
            dy * dy + (x * x) as f32
        };
        for x in (0..row.len()).filter(|x| row[*x] != NONE) {
            let mut start = f32::NEG_INFINITY;
            while let Some(&before) = self.centers.last() {
                start = (height(x) - height(before)) / (2 * (x - before)) as f32;
                if start > self.starts[self.starts.len() - 1] {
                    break;
                }
                self.centers.pop();
                self.starts.pop();
                start = f32::NEG_INFINITY;
            }
            self.centers.push(x);
            self.starts.push(start);
        }
    }

    fn fill(&self, row: &[u32], width: usize, out: &mut [u32]) {
        let mut k = 0;
        for (x, out) in out.iter_mut().enumerate() {
            while k + 1 < self.centers.len() && self.starts[k + 1] < x as f32 {
                k += 1;
            }
            if let Some(&center) = self.centers.get(k) {
                *out = row[center] * width as u32 + center as u32;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn matches_brute_force() {
        let (w, h) = (23, 17);
        let mut coverage = vec![0u8; w * h];
        for (x, y) in [(3, 4), (4, 4), (18, 2), (11, 15), (12, 15)] {
            coverage[y * w + x] = 255;
        }
        let fast = from_coverage(&coverage, w, h);
        for y in 0..h {
            for x in 0..w {
                let slow = (0..w * h)
                    .filter(|i| coverage[*i] > 0)
                    .map(|i| ((i % w) as f32 - x as f32).hypot((i / w) as f32 - y as f32) - 0.5)
                    .fold(f32::MAX, f32::min);
                assert!((fast[y * w + x] - slow).abs() < 1e-4, "{x},{y}");
            }
        }
    }

    #[test]
    fn half_covered_edge_moves_the_border() {
        // 오른쪽 경계가 x = 3.25 인 띠
        let coverage = [255, 255, 255, 64, 0, 0, 0, 0];
        let d = from_coverage(&coverage, 8, 1);
        assert!((d[5] - 2.25).abs() < 0.02, "{}", d[5]);
    }

    #[test]
    fn empty_input_is_far_everywhere() {
        assert!(from_coverage(&[0; 6], 3, 2).iter().all(|d| *d == f32::MAX));
    }
}
