//! 굽은 글자에서 경계까지의 거리를 구한다. 외곽선과 그림자가 이 거리 하나로 그려진다.

use crate::sprite::INSIDE;

/// 담을 수 있는 가장 먼 px
pub(crate) const FARTHEST: f32 = 30.0;

/// 한꺼번에 찾는 칸 수. 컴파일러가 벡터 명령으로 바꾸기 좋은 크기다.
const SPAN: usize = 16;

/// 거리 제곱 아래에 어느 열의 것인지를 붙인 값. 가장 작은 값이 가장 가까운 칸이고, 거리가 같으면 왼쪽 열이다.
type Key = u16;
const COLUMN_BITS: u32 = 6;
/// 바로 위아래의 칸일 때 붙이는 수. 왼쪽 열은 이보다 작다. 이만큼 옆까지만 볼 수 있다
const HERE: usize = 31;
/// 한꺼번에 찾는 칸들과 그 양옆
const AROUND: usize = SPAN + (1 << COLUMN_BITS);

/// 칠해진 정도만 있는 그림. 빈틈없이 `width * height` 칸이다.
#[derive(Clone, Copy)]
pub(crate) struct Coverage<'a> {
    pub cells: &'a [u8],
    pub width: usize,
    pub height: usize,
}

/// 줄마다, 세로로 가장 가까운 칠해진 칸까지의 줄 수와 그 칸의 칠해진 정도.
#[derive(Default)]
struct Rows {
    steps: Vec<u8>,
    ink: Vec<u8>,
}

impl Rows {
    /// 한 줄도 칠해지지 않은 때로 채운다.
    fn reset(&mut self, cells: usize, far: u8) {
        refill(&mut self.steps, cells, far);
        refill(&mut self.ink, cells, 0);
    }
}

/// 거리를 구하는 자리. 글자마다 다시 잡지 않게 들고 있는다.
pub(crate) struct Distance {
    below: Rows,
    above: Rows,
    /// 지금 줄의 칠해진 정도
    cover: Vec<u8>,
    /// 지금 줄에서 세로로 가장 가까운 칸. 양옆에 [`HERE`]칸 넘게 비어 있다
    keys: Vec<Key>,
    ink: Vec<u8>,
    /// 지금 줄의 담을 거리
    values: Vec<u8>,
    /// 거리 제곱마다 칸 가운데에서 칠해진 칸의 먼 끝까지
    roots: Box<[f32; 1 << (Key::BITS - COLUMN_BITS)]>,
    /// 칠해진 정도마다 경계를 옮기는 몫
    shares: Box<[f32; 256]>,
}

impl Distance {
    pub fn new() -> Self {
        Self {
            below: Rows::default(),
            above: Rows::default(),
            cover: Vec::new(),
            keys: Vec::new(),
            ink: Vec::new(),
            values: Vec::new(),
            roots: Box::new(core::array::from_fn(|square| (square as f32).sqrt() + 0.5)),
            shares: Box::new(core::array::from_fn(|ink| ink as f32 / 255.0)),
        }
    }

    /// 사방에 `spread`만큼 두르고 칸마다 칠해진 정도와 거리를 적는다. `spread`는 [`FARTHEST`]까지다.
    ///
    /// 거리는 가장 가까운 칠해진 칸까지 재고, 반쯤 칠해진 칸은 그만큼 경계를 옮겨 본다. `spread`보다 먼 곳은
    /// 모두 같은 값이라 그 안쪽만 찾는다.
    pub fn texels(&mut self, coverage: Coverage<'_>, spread: f32) -> Vec<[u8; 2]> {
        let Coverage { cells, width, height } = coverage;
        let pad = spread.ceil() as usize;
        let (w, h) = (width + pad * 2, height + pad * 2);
        // 반 칸은 경계를 옮겨 보는 몫이다.
        let far = ((spread + 0.5).ceil() as usize).min(HERE);
        // 줄 끝의 자투리도 한꺼번에 셈할 수 있게 폭을 맞춘다.
        let (inner, outer) = (width.next_multiple_of(SPAN), w.next_multiple_of(SPAN));

        let Self { below, above, cover, keys, ink, values, roots, shares } = self;
        below.reset(inner * (h + 1), far as u8);
        above.reset(inner, far as u8);
        refill(cover, pad + outer, 0);
        refill(keys, outer + AROUND, ((far * far) as Key) << COLUMN_BITS);
        refill(ink, outer + AROUND, 0);
        refill(values, outer, 0);
        let load = |cover: &mut [u8], y: usize| match y.checked_sub(pad).filter(|y| *y < height) {
            Some(y) => cover[pad..][..width].copy_from_slice(&cells[y * width..][..width]),
            None => cover.fill(0),
        };

        for y in (0..pad + height).rev() {
            let (steps, next) = below.steps[y * inner..].split_at_mut(inner);
            let (ink, next_ink) = below.ink[y * inner..].split_at_mut(inner);
            steps.copy_from_slice(&next[..inner]);
            ink.copy_from_slice(&next_ink[..inner]);
            load(cover, y);
            step(steps, ink, &cover[pad..], far as u8);
        }

        let mut texels = vec![[0, 0]; w * h];
        for (y, out) in texels.chunks_exact_mut(w).enumerate() {
            load(cover, y);
            step(&mut above.steps, &mut above.ink, &cover[pad..], far as u8);
            let mut lowest = far as u8;
            let below = below.steps[y * inner..].iter().zip(&below.ink[y * inner..]);
            let above = above.steps.iter().zip(&above.ink);
            let line = keys[HERE + pad..].iter_mut().zip(&mut ink[HERE + pad..]);
            // 값을 먼저 모두 읽어 두어야 갈래 없는 벡터 명령이 된다.
            for (((key, ink), (&up, &up_ink)), (&down, &down_ink)) in line.zip(above).zip(below) {
                let steps = up.min(down);
                lowest = lowest.min(steps);
                *key = (Key::from(steps) * Key::from(steps)) << COLUMN_BITS;
                *ink = if up <= down { up_ink } else { down_ink };
            }
            for (at, values) in values.as_chunks_mut::<SPAN>().0.iter_mut().enumerate() {
                let ink = around(ink, at);
                let mut distances = [0.0; SPAN];
                let nearest = nearest(around(keys, at), far, Key::from(lowest));
                for (i, (distance, key)) in distances.iter_mut().zip(nearest).enumerate() {
                    let ink = ink[i + usize::from(key) % (1 << COLUMN_BITS)];
                    *distance = roots[usize::from(key >> COLUMN_BITS)] - shares[usize::from(ink)];
                }
                *values = distances.map(|distance| {
                    (((distance + INSIDE) / (spread + INSIDE)).min(1.0) * 255.0 + 0.5) as i32 as u8
                });
            }
            for ((out, cover), value) in out.iter_mut().zip(&cover[..]).zip(&values[..]) {
                *out = [*cover, *value];
            }
        }
        texels
    }
}

fn refill<T: Copy>(line: &mut Vec<T>, len: usize, value: T) {
    line.clear();
    line.resize(len, value);
}

/// `at`번째로 한꺼번에 찾을 칸들과 그 양옆.
fn around<T>(line: &[T], at: usize) -> &[T; AROUND] {
    line[at * SPAN..].first_chunk().unwrap()
}

/// 칸마다 가장 작은 값을 찾는다. `lowest`는 이 줄에서 가장 작은 줄 수다.
fn nearest(keys: &[Key; AROUND], far: usize, lowest: Key) -> [Key; SPAN] {
    let window = |at: usize| -> &[Key; SPAN] { keys[at..].first_chunk().unwrap() };
    let mut best = window(HERE).map(|key| key + HERE as Key);
    for aside in 1..far.min(HERE + 1) {
        let square = (aside * aside) as Key;
        // 이보다 먼 열은 더 가까울 수 없다.
        if best.iter().fold(0, |a, b| a.max(*b)) < (square + lowest * lowest) << COLUMN_BITS {
            break;
        }
        let (left, right) = (window(HERE - aside), window(HERE + aside));
        let square = square << COLUMN_BITS;
        let (to_left, to_right) = (square + (HERE - aside) as Key, square + (HERE + aside) as Key);
        for i in 0..SPAN {
            let (left, right) = (left[i].saturating_add(to_left), right[i].saturating_add(to_right));
            best[i] = best[i].min(left).min(right);
        }
    }
    best
}

/// 한 줄 나아간다. 칠해진 칸에서 0 부터 다시 센다.
fn step(steps: &mut [u8], ink: &mut [u8], cover: &[u8], far: u8) {
    for ((steps, ink), &cover) in steps.iter_mut().zip(ink).zip(cover) {
        let (further, last) = ((*steps + 1).min(far), *ink);
        *steps = if cover > 0 { 0 } else { further };
        *ink = if cover > 0 { cover } else { last };
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 모든 칠해진 칸과 견준다. 거리가 같으면 왼쪽 열, 그다음 위쪽 칸이다.
    fn slow(coverage: Coverage<'_>, spread: f32) -> Vec<[u8; 2]> {
        let Coverage { cells, width, height } = coverage;
        let pad = spread.ceil() as usize;
        let inked = |x: usize, y: usize| Some(cells[y * width + x]).filter(|c| *c > 0);
        let sources: Vec<_> = (0..width)
            .flat_map(|x| (0..height).filter_map(move |y| Some((x + pad, y + pad, inked(x, y)?))))
            .collect();
        let mut out = Vec::new();
        for y in 0..height + pad * 2 {
            for x in 0..width + pad * 2 {
                let away = |s: &&(usize, usize, u8)| (s.0.abs_diff(x).pow(2) + s.1.abs_diff(y).pow(2), s.0);
                let value = sources.iter().min_by_key(away).map_or(1.0, |s| {
                    let distance = (s.0 as f32 - x as f32).hypot(s.1 as f32 - y as f32);
                    let distance = distance + 0.5 - s.2 as f32 / 255.0;
                    ((distance + INSIDE) / (spread + INSIDE)).clamp(0.0, 1.0)
                });
                let here = sources.iter().find(|s| (s.0, s.1) == (x, y)).map_or(0, |s| s.2);
                out.push([here, (value * 255.0 + 0.5) as u8]);
            }
        }
        out
    }

    #[test]
    fn matches_brute_force() {
        let mut distance = Distance::new();
        let mut seed = 7u32;
        let mut random = || {
            seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            seed >> 16
        };
        // 드문드문한 것부터 빽빽한 것까지. 앞에 쓰던 자리가 남아도 되는지도 함께 본다.
        for (width, height, every) in
            [(23, 17, 90), (40, 9, 30), (5, 31, 8), (18, 18, 2), (1, 1, 1), (9, 4, 999)]
        {
            let cells: Vec<u8> =
                (0..width * height).map(|_| if random() % every == 0 { random() as u8 } else { 0 }).collect();
            let coverage = Coverage { cells: &cells, width, height };
            for spread in [4.0, 6.5, 12.0, 20.0, FARTHEST] {
                assert!(distance.texels(coverage, spread) == slow(coverage, spread), "{width} {spread}");
            }
        }
    }

    #[test]
    fn half_covered_edge_moves_the_border() {
        // 오른쪽 경계가 x = 3.25 인 띠
        let coverage = Coverage { cells: &[255, 255, 255, 64], width: 4, height: 1 };
        let texels = Distance::new().texels(coverage, 4.0);
        let d = texels[4 * 12 + 4 + 5][1] as f32 / 255.0 * 5.0 - INSIDE;
        assert!((d - 2.25).abs() < 0.02, "{d}");
    }

    #[test]
    fn empty_input_is_far_everywhere() {
        let coverage = Coverage { cells: &[0; 6], width: 3, height: 2 };
        assert!(Distance::new().texels(coverage, 4.0).iter().all(|t| *t == [0, 255]));
    }
}
