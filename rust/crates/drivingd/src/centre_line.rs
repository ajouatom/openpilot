//! The end of a left turn: the oncoming lanes' stop bar ends at the centre
//! line. Where that corner is seen on the road and the model path would put the
//! car over the line, the left curvature is limited so that the car stays right
//! of it. Only left steering is taken away; nothing is ever added to the right.
//! Metres, left positive. How it was chosen and what it does over all recorded
//! left turns: 06_dev/left_end_20261230/leftline.md.
use std::{
    collections::VecDeque,
    sync::mpsc::{sync_channel, Receiver, SyncSender},
    time::{Duration, Instant},
};

/// false = log only: the search and the decision run and are written to the log,
/// the curvature stays as it is. Until the time from picture to use is known on
/// the comma (it must be 0.1 s or less).
pub const STEER: bool = false;

/// The road from above: 3 to 30 m ahead of the camera, 11 m to both sides, 0.1 m.
const ROWS: usize = 270;
const COLS: usize = 220;
const PIXELS: usize = ROWS * COLS;
/// The same on axes along (4 to 24 m) and across (-4 to 8 m) a road direction.
const ALONG: usize = 200;
const ACROSS: usize = 120;
const CELLS: usize = ALONG * ACROSS;
/// A corner counts up to 16.3 m.
const NEAR: usize = 123;
/// The camera in front of the rear axle, and half the car's width.
const CAMERA_M: f64 = 1.7;
const HALF_WIDTH_M: f64 = 0.95;

/// Seen paint, in the rear axle's frame.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Corner {
    score: f64,
    x: f64,
    y: f64,
    heading: f64,
    /// The share of paint before the bar and right of the line.
    crossing: f64,
}

/// NV12 pixels of the front camera and how it looks at the road.
pub struct View<'a> {
    pub pixels: &'a [u8],
    pub stride: usize,
    pub uv_offset: usize,
    /// Width, height and focal length.
    pub camera: [f64; 3],
    /// Device from road (`bus::rotation`), and the camera's height over it.
    pub device: [[f64; 3]; 3],
    pub height: f64,
}

/// Brightness and yellow (red does not count) of the road from above; brightness 0 = not in the picture.
struct Road(Vec<[f32; 2]>);

fn paint_of([y, blue, red]: [u8; 3]) -> [f32; 2] {
    let [blue, red] = [blue, red].map(|c| f32::from(c) - 128.);
    [y.into(), (-blue).min(-2. * blue - red)]
}

impl Road {
    fn new(view: &View<'_>) -> Self {
        let [width, height, focal] = view.camera;
        let mut road = vec![[0.; 2]; PIXELS];
        for (cell, paint) in road.iter_mut().enumerate() {
            let x = 3.05 + (cell / COLS) as f64 * 0.1;
            let right = (cell % COLS) as f64 * 0.1 - 10.95;
            let [ahead, side, down] = view
                .device
                .map(|r| r[0] * x + r[1] * right + r[2] * view.height);
            let u = (focal * side / ahead + width / 2.).round();
            let v = (focal * down / ahead + height / 2.).round();
            if ahead <= 0. || u < 0. || v < 0. || u >= width || v >= height {
                continue;
            }
            let (u, v) = (u as usize, v as usize);
            let uv = view.uv_offset + v / 2 * view.stride + u / 2 * 2;
            if let (Some(&y), Some(c)) = (
                view.pixels.get(v * view.stride + u),
                view.pixels.get(uv..uv + 2),
            ) {
                *paint = paint_of([y, c[0], c[1]]);
            }
        }
        Self(road)
    }

    /// The cell at a place in the camera's frame.
    fn at(&self, x: f32, y: f32) -> [f32; 2] {
        // Rounds: the half is added here, the fraction dropped below.
        let (row, col) = ((x - 3.) * 10., (11. - y) * 10.);
        if row >= 0. && col >= 0. && row < ROWS as f32 && col < COLS as f32 {
            self.0[row as usize * COLS + col as usize]
        } else {
            [0.; 2]
        }
    }

    /// The road on axes along and across a heading.
    fn turned(&self, heading: f32, light: &mut [f32], yellow: &mut [f32], seen: &mut [bool]) {
        let (sin, cos) = heading.sin_cos();
        for cell in 0..CELLS {
            let (s, l) = place(cell / ACROSS, cell % ACROSS);
            [light[cell], yellow[cell]] = self.at(s * cos - l * sin, s * sin + l * cos);
            seen[cell] = light[cell] > 0.;
        }
    }

    /// The middle brightness of the picture.
    fn middle(&self) -> Option<f32> {
        let mut count = [0_u32; 256];
        self.0
            .iter()
            .for_each(|paint| count[paint[0] as usize] += 1);
        let total: u32 = count[1..].iter().sum();
        let mut sum = 0;
        let level = (1..256).find(|&i| {
            sum += count[i];
            2 * sum >= total
        })?;
        (total >= 2000).then_some((level as f32).max(12.))
    }
}

/// Counts over any box of cells.
struct Boxes(Vec<[u32; 2]>);
impl Boxes {
    fn new(paint: &[u8], seen: &[bool]) -> Self {
        let mut sums = vec![[0; 2]; (ALONG + 1) * (ACROSS + 1)];
        for i in 0..ALONG {
            let mut row = [0; 2];
            for j in 0..ACROSS {
                row[0] += u32::from(paint[i * ACROSS + j] > 0);
                row[1] += u32::from(seen[i * ACROSS + j]);
                let above = sums[i * (ACROSS + 1) + j + 1];
                sums[(i + 1) * (ACROSS + 1) + j + 1] = [above[0] + row[0], above[1] + row[1]];
            }
        }
        Self(sums)
    }
    /// The share of paint, None where the road is hardly seen.
    fn share(&self, along: [i32; 2], across: [i32; 2]) -> Option<f32> {
        let [a, b] = along.map(|i| i.clamp(0, ALONG as i32) as usize * (ACROSS + 1));
        let [c, d] = across.map(|j| j.clamp(0, ACROSS as i32) as usize);
        let sum =
            |t: usize| self.0[b + d][t] + self.0[a + c][t] - self.0[b + c][t] - self.0[a + d][t];
        (sum(1) >= 200).then(|| sum(0) as f32 / sum(1) as f32)
    }
}

/// Light a bar must have over the road 0.7 m before and behind it, and a line
/// over the road 0.5 m beside it (shares of the middle brightness); how much
/// yellower paint is than the road.
const BAR_LIGHT: f32 = 0.04;
const LINE_LIGHT: f32 = 0.05;
const YELLOW: f32 = 1.4;
/// A corner below this says nothing (`SEEN` sums them up).
const LEAST: f32 = 0.5;

/// The corner of the oncoming stop bar and the centre line: a bar 2.5 m to the
/// left of a yellow line, nothing to the right of it, the crosswalk before the
/// bar and not behind it. `heading` is where the model path points.
fn find(road: &Road, heading: f32) -> Option<Corner> {
    let middle = road.middle()?;
    let (bar_light, line_light) = ((BAR_LIGHT * middle).max(2.), (LINE_LIGHT * middle).max(3.));
    let mut best = Seen::default();
    let mut light = vec![0_f32; CELLS];
    let mut yellow = vec![0_f32; CELLS];
    let mut seen = vec![false; CELLS];
    let mut bars: [Bars; 5] = Default::default();
    for turn in -3..=3 {
        let heading = heading + (turn as f32 * 4.).to_radians();
        let (sin, cos) = heading.sin_cos();
        road.turned(heading, &mut light, &mut yellow, &mut seen);
        let paint = lines(&light, &yellow, &seen, line_light);
        // Yellow paint near each cell, 2.5 m before to 2.5 m behind it.
        let mut sums = vec![[0_u16; 2]; CELLS + ACROSS];
        for cell in 0..CELLS {
            let across = cell % ACROSS;
            let near = &paint[cell - across.min(1)..=cell + usize::from(across + 1 < ACROSS)];
            let [paint, road] = sums[cell];
            sums[cell + ACROSS] = [
                paint + u16::from(near.contains(&3)),
                road + u16::from(seen[cell]),
            ];
        }
        let line = |i: usize, j: usize| {
            let (a, b) = (
                sums[i.saturating_sub(25) * ACROSS + j],
                sums[(i + 25).min(ALONG) * ACROSS + j],
            );
            let road = b[1] - a[1];
            if road < 25 {
                0.
            } else {
                (f32::from(b[0] - a[0]) / f32::from(road) / 0.5).min(1.)
            }
        };
        let lines: Vec<f32> = (0..CELLS)
            .map(|cell| line(cell / ACROSS, cell % ACROSS))
            .collect();
        let columns: Vec<usize> = (6..ACROSS - 20)
            .filter(|j| (0..NEAR).any(|i| lines[i * ACROSS + j] >= LEAST))
            .collect();
        let (Some(first), Some(last)) = (columns.first(), columns.last()) else {
            continue;
        };
        let on = |i: &usize| {
            lines[i * ACROSS..(i + 1) * ACROSS]
                .iter()
                .any(|&l| l >= LEAST)
        };
        let rows = (0..NEAR).find(on).unwrap_or(0)..(0..NEAR).rfind(on).map_or(0, |i| i + 1);
        let boxes = Boxes::new(&paint, &seen);
        for (bars, skew) in bars.iter_mut().zip(-2..=2) {
            bars.set(&light, &seen, skew, bar_light, first - 6..last + 28, &rows);
        }
        for &j in &columns {
            let k = j as i32;
            let side = [k - 35, k + 35];
            for row in rows.clone() {
                let line = lines[row * ACROSS + j];
                if line < LEAST {
                    continue;
                }
                let along = row as i32;
                let before = boxes.share([along - 80, along - 15], side).unwrap_or(0.);
                let behind = boxes.share([along + 15, along + 80], side).unwrap_or(-1.);
                let order = 1. - 4. * (behind - before - 0.05).max(0.);
                let score = bars
                    .iter()
                    .filter_map(|bars| {
                        let bar = bars.share(row, 0, j, k + 3..k + 28, 17)?;
                        let right = bars.share(row, 0, j, k - 28..k - 4, 1).unwrap_or(0.);
                        (bar >= 0.7 && right < 0.4).then_some(bar * (1. - right))
                    })
                    .fold(0., f32::max)
                    * line
                    * order.max(0.);
                if score > best.score {
                    let (s, l) = place(row, j);
                    best = Seen {
                        score,
                        x: s * cos - l * sin,
                        y: s * sin + l * cos,
                        heading,
                        // A bar that goes on to the right at any skew is ours too.
                        clear: bars.iter().all(|bars| {
                            [-2, 0, 2].iter().all(|&off| {
                                bars.share(row, off, j, k - 28..k - 4, 1)
                                    .is_none_or(|right| right < 0.4)
                            })
                        }) && behind <= before.max(0.1)
                            && boxes
                                .share([along - 15, along + 40], [k - 29, k - 4])
                                .is_none_or(|paint| paint <= 0.06),
                    };
                }
            }
        }
    }
    if best.score < LEAST || !best.clear {
        return None;
    }
    best.straighten(road, line_light);
    Some(Corner {
        score: best.score.into(),
        x: f64::from(best.x) + CAMERA_M,
        y: best.y.into(),
        heading: best.heading.into(),
        crossing: best.crossing(road, line_light).into(),
    })
}

fn place(along: usize, across: usize) -> (f32, f32) {
    (4. + along as f32 * 0.1, across as f32 * 0.1 - 4.)
}

#[derive(Default)]
struct Seen {
    score: f32,
    x: f32,
    y: f32,
    heading: f32,
    /// Nothing says that it is another corner: the bar goes on to the right, the
    /// crosswalk is behind it, or paint lies on the own road right of the line.
    /// Then the picture says nothing; the next best corner is no better.
    clear: bool,
}

impl Seen {
    /// The share of paint before the bar and 0.8 to 3.2 m right of the line. Needs the
    /// straightened line, or that line itself gets in.
    fn crossing(&self, road: &Road, line_light: f32) -> f32 {
        let (mut light, mut yellow) = (vec![0.; CELLS], vec![0.; CELLS]);
        let mut seen = vec![false; CELLS];
        road.turned(self.heading, &mut light, &mut yellow, &mut seen);
        let boxes = Boxes::new(&lines(&light, &yellow, &seen, line_light), &seen);
        let (sin, cos) = self.heading.sin_cos();
        let along = ((self.x * cos + self.y * sin - 4.) * 10.) as i32;
        let line = ((self.y * cos - self.x * sin + 4.) * 10.) as i32;
        boxes
            .share([along - 80, along - 15], [line - 32, line - 8])
            .unwrap_or(0.)
    }

    /// The line's direction to 1 degree: where the paint is strongest from 2 m
    /// before the corner to 8 m behind it.
    fn straighten(&mut self, road: &Road, line_light: f32) {
        let mut best = (0., 0., 0.);
        for degrees in -8..=8_i8 {
            let (sin, cos) = (self.heading + f32::from(degrees).to_radians()).sin_cos();
            let mut sums = [[0_f32; 3]; 17];
            for i in 0..50 {
                let s = i as f32 * 0.2 - 2.;
                for (j, sum) in sums.iter_mut().enumerate() {
                    let l = (j as f32 - 8.) * 0.1;
                    let [light, yellow] =
                        road.at(self.x + s * cos - l * sin, self.y + s * sin + l * cos);
                    let seen = f32::from(u8::from(light > 0.));
                    *sum = [sum[0] + light, sum[1] + yellow * seen, sum[2] + seen];
                }
            }
            let mean = |j: usize, t: usize| {
                let three = &sums[j - 1..=j + 1];
                three.iter().map(|s| s[t]).sum::<f32>()
                    / three.iter().map(|s| s[2]).sum::<f32>().max(1.)
            };
            for k in (5..12).filter(|&k| sums[k][2] >= 25.) {
                let over = |t| mean(k, t) - (mean(k - 4, t) + mean(k + 4, t)) / 2.;
                let paint = (over(0) / line_light).clamp(0., 3.) + (over(1) / YELLOW).clamp(0., 3.)
                    - 0.05 * f32::from(degrees).abs();
                if paint > best.0 {
                    best = (paint, f32::from(degrees), (k as f32 - 8.) * 0.1);
                }
            }
        }
        self.heading += best.1.to_radians();
        self.x -= best.2 * self.heading.sin();
        self.y += best.2 * self.heading.cos();
    }
}

/// Lines along the road, 0.3 m wide means over 0.9 m: 1 white, 3 yellow.
fn lines(light: &[f32], yellow: &[f32], seen: &[bool], line_light: f32) -> Vec<u8> {
    let mean = |values: &[f32]| {
        let mut wide = vec![0_f32; CELLS];
        for (wide, row) in wide
            .chunks_exact_mut(ACROSS)
            .zip(values.chunks_exact(ACROSS))
        {
            for (wide, v) in wide[1..].iter_mut().zip(row.windows(3)) {
                *wide = (v[0] + v[1] + v[2]) / 27.;
            }
        }
        let mut long = vec![0_f32; CELLS];
        for i in 4..ALONG - 4 {
            let long = &mut long[i * ACROSS..(i + 1) * ACROSS];
            for row in wide[(i - 4) * ACROSS..(i + 5) * ACROSS].chunks_exact(ACROSS) {
                long.iter_mut().zip(row).for_each(|(sum, v)| *sum += v);
            }
        }
        long
    };
    let (light, yellow) = (mean(light), mean(yellow));
    let mut paint = vec![0; CELLS];
    for i in 4..ALONG - 4 {
        for j in 6..ACROSS - 6 {
            let cell = i * ACROSS + j;
            if !(seen[cell] && seen[cell - 5] && seen[cell + 5]) {
                continue;
            }
            let (y, sides) = (light[cell], [cell - 5, cell + 5]);
            let bright = y - light[sides[0]].max(light[sides[1]]);
            // White paint in yellow light is as yellow as the road, for its brightness.
            let colour = sides
                .map(|s| yellow[cell] - yellow[s] * (y / light[s].max(1.)).max(1.))
                .into_iter()
                .fold(
                    yellow[cell] - yellow[sides[0]].max(yellow[sides[1]]),
                    f32::min,
                );
            paint[cell] = if colour > YELLOW && bright > 0. {
                3
            } else {
                u8::from(bright > line_light)
            };
        }
    }
    paint
}

/// Bars across the road at one skew (0.2 m along per 1 m across and step).
#[derive(Default)]
struct Bars {
    skew: f32,
    /// Brightness on straightened axes, and its mean over 0.5 m across; -1 = not seen.
    straight: Vec<f32>,
    mean: Vec<f32>,
    /// 1 seen, 3 bar.
    hit: Vec<u8>,
    /// Bar and seen cells left of each cell.
    sums: Vec<[u8; 2]>,
}

impl Bars {
    fn set(
        &mut self,
        light: &[f32],
        seen: &[bool],
        skew: i32,
        bar_light: f32,
        columns: std::ops::Range<usize>,
        rows: &std::ops::Range<usize>,
    ) {
        self.skew = skew as f32 * 0.2;
        self.straight.resize(CELLS, -1.);
        self.mean.resize(CELLS, -1.);
        self.hit.resize(CELLS, 0);
        self.sums.resize(ALONG * (ACROSS + 1), [0; 2]);
        let columns = columns.start.saturating_sub(30)..(columns.end + 2).min(ACROSS);
        let ends = [columns.start, columns.end - 1].map(|j| self.offset(j));
        let first = (rows.start as i32 - 2 - ends[0].max(ends[1])).max(8) as usize;
        let last = (rows.end as i32 + 2 - ends[0].min(ends[1])).clamp(0, ALONG as i32 - 8) as usize;
        for j in columns.clone() {
            let offset = self.offset(j);
            for i in first - 8..(last + 8).min(ALONG) {
                let row = i as i32 + offset;
                let cell = row.max(0) as usize * ACROSS + j;
                self.straight[i * ACROSS + j] = if row >= 1
                    && row < ALONG as i32 - 1
                    && seen[cell - ACROSS]
                    && seen[cell]
                    && seen[cell + ACROSS]
                {
                    (light[cell - ACROSS] + light[cell] + light[cell + ACROSS]) / 3.
                } else {
                    -1.
                };
            }
        }
        for i in first - 8..(last + 8).min(ALONG) {
            for j in columns.start + 2..columns.end - 2 {
                let five = &self.straight[i * ACROSS + j - 2..=i * ACROSS + j + 2];
                self.mean[i * ACROSS + j] = if five.iter().all(|&y| y >= 0.) {
                    five.iter().sum::<f32>() / 5.
                } else {
                    -1.
                };
            }
        }
        for i in first - 1..(last + 1).min(ALONG - 7) {
            for j in columns.start + 2..columns.end - 2 {
                let cell = i * ACROSS + j;
                let [near, y, far] =
                    [cell - 7 * ACROSS, cell, cell + 7 * ACROSS].map(|c| self.mean[c]);
                self.hit[cell] = if near >= 0. && y >= 0. && far >= 0. {
                    1 + 2 * u8::from(y - near.max(far) > bar_light)
                } else {
                    0
                };
            }
        }
        for i in first..last {
            let row = i * (ACROSS + 1);
            let mut sum = [0; 2];
            self.sums[row..=row + columns.start + 2].fill(sum);
            for j in columns.start + 2..columns.end - 2 {
                let cell = i * ACROSS + j;
                let hit = &self.hit;
                sum[0] += (hit[cell - ACROSS] | hit[cell] | hit[cell + ACROSS]) >> 1;
                sum[1] += hit[cell] & 1;
                self.sums[row + j + 1] = sum;
            }
            self.sums[row + columns.end - 1..=row + ACROSS].fill(sum);
        }
    }

    fn offset(&self, across: usize) -> i32 {
        (self.skew * place(0, across).1 * 10.).round() as i32
    }

    /// The share of bar in a strip `off` cells along from the one through a cell.
    fn share(
        &self,
        row: usize,
        off: i32,
        column: usize,
        across: std::ops::Range<i32>,
        least: u8,
    ) -> Option<f32> {
        let along = row as i32 - self.offset(column) + off;
        if !(8..ALONG as i32 - 8).contains(&along) {
            return None;
        }
        let [a, b] = [across.start, across.end]
            .map(|j| self.sums[along as usize * (ACROSS + 1) + j.clamp(0, ACROSS as i32) as usize]);
        let seen = b[1] - a[1];
        (seen >= least).then(|| f32::from(b[0] - a[0]) / f32::from(seen))
    }
}

/// Between two searches.
const EVERY_S: f64 = 0.09;
/// Frames farther apart start anew.
const GAP_S: f64 = 0.3;
/// The car has turned left this far, and still does, at these speeds.
const TURNED_DEG: f64 = 45.;
const TURNING: f64 = 0.01;
const SPEED: std::ops::RangeInclusive<f64> = 4. ..=11.;
/// Corners count for this long, until their scores add up.
const SEEN_S: f64 = 0.75;
const SEEN: f64 = 1.9;
/// The crosswalk goes on to the right of the centre line, over our own lane. Beside
/// a yellow kerb line there is none, whatever looks like a bar there. In one of the
/// finds is enough: that side comes into the picture last.
const CROSSING: f64 = 0.08;
/// The model path's time over the line: metres of the car's left side beyond
/// this one (its middle is on the line), added up over time. A jump of the
/// prediction stays below.
const OVER_M: f64 = 0.9;
const OVER_MS: f64 = 0.05;
/// The path counts to here behind the bar, the line holds to there.
const PATH_M: f64 = 6.;
const LINE_M: f64 = 12.;
/// From the car's middle to the line.
const ROOM_M: f64 = HALF_WIDTH_M + 0.4;
/// 1/m per second.
const RATE: f64 = 0.24;
/// A line with a car of our way left of it is not the centre line: the car faces
/// our way, drives (m/s) this near, and was seen there so many times in this time.
/// The corner radar turns a standing car round now and then, so those do not count,
/// and says 0 when it does not know: the car must drive the way it faces.
const OUR_WAY_DEG: std::ops::RangeInclusive<f64> = -20. ..=60.;
const DRIVES: f64 = 2.;
const CAR_M: std::ops::RangeInclusive<f64> = 1. ..=45.;
const CAR_S: f64 = 1.;
const CAR_TIMES: usize = 6;
const CAR_LEFT_M: f64 = 0.5;
/// From the rear axle to the front bumper.
const FRONT_M: f64 = 3.85;
/// Our own lane lies between the centre line and the right road edge: the least
/// room, with the edge taken nearer by its spread (in a turn the model sees it
/// too far out by about that much).
const LANE_M: f64 = 2.;
/// The model path is off the line for this long: the act is over.
const CLEAR_S: f64 = 0.3;
/// The farthest one turn may bring the car to the right, counted from the curvature
/// taken away.
const MOVE_M: f64 = 3.;

/// An object of the corner radar: metres from the middle of the front bumper, m/s
/// as the radar sees it, rad.
#[derive(Clone, Copy, Debug)]
pub struct Car {
    pub id: u64,
    pub x: f64,
    pub y: f64,
    pub vx: f64,
    pub vy: f64,
    pub heading: f64,
}

pub struct Step<'a> {
    pub t: f64,
    pub speed: f64,
    pub yaw_rate: f64,
    pub curvature: f64,
    /// The model path, x and y.
    pub path: &'a [[f64; 2]],
    /// The model's right road edge, x and y from the camera, and its spread.
    pub edge: &'a [[f64; 2]],
    pub spread: f64,
    /// What came from the corner radar since the last step.
    pub cars: &'a [Car],
    /// The driver steers to the left.
    pub hand_left: bool,
    /// Steering is ours.
    pub active: bool,
}

/// The curvature (right positive) after `cut` of the left curvature is taken away.
pub fn steered(curvature: f64, cut: f64, steer: bool) -> f64 {
    if steer && cut > 0. {
        curvature + cut
    } else {
        curvature
    }
}

/// `line` (x and y, x ascending) at `x`; its ends go on level.
fn at(line: &[[f64; 2]], x: f64) -> Option<f64> {
    let i = line.partition_point(|p| p[0] < x);
    match (i.checked_sub(1).map(|i| line[i]), line.get(i)) {
        (Some(a), Some(b)) => Some(a[1] + (b[1] - a[1]) * (x - a[0]) / (b[0] - a[0])),
        (Some(a), None) => Some(a[1]),
        (None, b) => b.map(|b| b[1]),
    }
}

/// A line on the road, or the car: place and heading in a frame fixed to the ground.
#[derive(Clone, Copy, Default)]
struct Pose {
    x: f64,
    y: f64,
    heading: f64,
}

impl Pose {
    /// How far a place is along and to the left.
    fn of(&self, x: f64, y: f64) -> (f64, f64) {
        let (sin, cos) = self.heading.sin_cos();
        let (x, y) = (x - self.x, y - self.y);
        (cos * x + sin * y, cos * y - sin * x)
    }
    fn ahead(&self, x: f64, y: f64) -> (f64, f64) {
        let (sin, cos) = self.heading.sin_cos();
        (self.x + cos * x - sin * y, self.y + sin * x + cos * y)
    }
}

/// One model frame: its time, where the car was and the path it wanted.
#[derive(Clone, Default)]
struct Moment {
    t: f64,
    car: Pose,
    path: Vec<[f64; 2]>,
}

impl Moment {
    fn path_at(&self, x: f64) -> f64 {
        at(&self.path, x).unwrap_or_default()
    }

    /// Where the path points 15 m on.
    fn heading(&self) -> f32 {
        let end = self.path.partition_point(|p| p[0] < 15.).max(1);
        let end = end.min(self.path.len().saturating_sub(1));
        match end.checked_sub(1).map(|start| &self.path[start..=end]) {
            Some([a, b]) => (b[1] - a[1]).atan2(b[0] - a[0]) as f32,
            _ => 0.,
        }
    }
}

/// The search has its own thread: the model loop has no time to spare.
struct Search {
    ask: SyncSender<(Moment, Road)>,
    done: Receiver<(Moment, Option<Corner>, Duration)>,
    busy: bool,
}

impl Search {
    fn start(schedule: fn() -> std::io::Result<()>) -> std::io::Result<Self> {
        let (ask, asked) = sync_channel::<(Moment, Road)>(1);
        let (tell, done) = sync_channel(1);
        std::thread::Builder::new()
            .name("centre-line".into())
            .spawn(move || {
                if schedule().is_err() {
                    return;
                }
                for (moment, road) in asked {
                    let start = Instant::now();
                    let corner = find(&road, moment.heading());
                    if tell.send((moment, corner, start.elapsed())).is_err() {
                        return;
                    }
                }
            })?;
        Ok(Self {
            ask,
            done,
            busy: false,
        })
    }
}

#[derive(Default)]
pub struct CentreLine {
    search: Option<Search>,
    /// The last picture searched.
    asked: f64,
    state: State,
    told: Told,
}

/// What the log says, and has said, about this turn.
#[derive(Default)]
struct Told {
    seen: bool,
    limiting: bool,
    searches: u32,
    /// All searches, the longest one, the longest time to copy the frame and
    /// build a road picture.
    search: Duration,
    longest: Duration,
    build: Duration,
    /// The longest time from a picture to the model frame that used it.
    age: f64,
    refused: u32,
    /// Finds right of a car that goes our way.
    thrown: u32,
    cut: f64,
    moved: f64,
}

impl CentreLine {
    /// Whether the picture of this frame is worth a search, and there is time for it.
    pub fn looking(&self) -> bool {
        self.state.looking
            && self.state.now.t - self.asked >= EVERY_S
            && self.search.as_ref().is_none_or(|search| !search.busy)
    }

    /// Search the picture of the last step.
    /// `start` is before the frame was copied: the model loop pays for that too.
    pub fn look(&mut self, view: &View<'_>, start: Instant, schedule: fn() -> std::io::Result<()>) {
        self.asked = self.state.now.t;
        if self.search.is_none() {
            // Without the thread the car drives as without the limit.
            self.search = Search::start(schedule).ok();
        }
        if let Some(search) = &mut self.search {
            // Stays busy, and so silent, if the thread has ended.
            search.busy = true;
            let road = Road::new(view);
            self.told.build = self.told.build.max(start.elapsed());
            let _ = search.ask.try_send((self.state.now.clone(), road));
        }
    }

    /// The left curvature to take away (0 or more) on this model frame.
    pub fn step(&mut self, input: &Step<'_>) -> f64 {
        if let Some(search) = &mut self.search {
            if let Ok((moment, corner, took)) = search.done.try_recv() {
                search.busy = false;
                self.told.searches += 1;
                self.told.search += took;
                self.told.longest = self.told.longest.max(took);
                self.told.age = self.told.age.max(input.t - moment.t);
                if let Some(corner) = corner {
                    self.told.thrown += u32::from(!self.state.found(&moment, corner));
                }
            }
        }
        let cut = self.state.step(input);
        self.told.refused += u32::from(self.state.refused);
        self.told.cut = self.told.cut.max(cut);
        self.told.moved = self.told.moved.max(self.state.moved);
        cut
    }

    /// For the log: a line came to be known, it began to limit, the turn is over.
    pub fn report(&mut self) -> Option<String> {
        let (known, limiting) = (self.state.line.is_some(), self.state.limiting);
        let told = &mut self.told;
        let news = (known && !told.seen, limiting && !told.limiting);
        (told.seen, told.limiting) = (told.seen || known, told.limiting || limiting);
        let only = if STEER { "" } else { " (log only)" };
        let ms = |time: Duration| time.as_secs_f64() * 1e3;
        let what = match news {
            (_, true) => "the model path is over it, less left steering",
            (true, _) => "seen",
            _ => {
                let busy = self.search.as_ref().is_some_and(|search| search.busy);
                if told.searches == 0 || self.state.looking || known || busy || self.state.cut > 0.
                {
                    return None;
                }
                let told = std::mem::take(told);
                return Some(format!(
                    "centre line: turn over{only}; {} searches of {:.1} ms, longest {:.1} ms, \
                     road picture up to {:.2} ms, picture to use up to {:.2} s, {}, \
                     our right side {} times, {} finds right of a car going our way, up to {:.4} 1/m less for {:.1} m to the right",
                    told.searches,
                    ms(told.search) / f64::from(told.searches),
                    ms(told.longest),
                    ms(told.build),
                    told.age,
                    if told.seen { "seen" } else { "not seen" },
                    told.refused,
                    told.thrown,
                    told.cut,
                    told.moved,
                ));
            }
        };
        let line = self.state.line.unwrap_or_default();
        let (along, left) = line.of(self.state.now.car.x, self.state.now.car.y);
        Some(format!(
            "centre line: {what}{only}; {:.1} m to the bar, {:.1} m right of the line, search up to {:.1} ms",
            -along,
            -left,
            ms(told.longest)
        ))
    }
}

#[derive(Default)]
struct State {
    /// The first frame since the last reset, and this one.
    since: Option<f64>,
    now: Moment,
    /// Headings of the last second; where the left turn began.
    past: VecDeque<f64>,
    begun: f64,
    looking: bool,
    seen: VecDeque<(f64, Pose, Corner)>,
    /// Where the cars that go our way were in the last second, and their number.
    ours: VecDeque<(f64, u64, (f64, f64))>,
    line: Option<Pose>,
    over: f64,
    limiting: bool,
    /// The path has been off the line since.
    clear: f64,
    cut: f64,
    /// Heading taken away in this turn, how far right that brings the car, and
    /// whether that was enough.
    less: f64,
    moved: f64,
    spent: bool,
    /// The line of this frame lies on our own right side.
    refused: bool,
}

impl State {
    /// A corner found in the picture of an earlier moment. False = thrown out, a
    /// car that goes our way is left of it.
    fn found(&mut self, then: &Moment, corner: Corner) -> bool {
        let side = (then.path_at(corner.x) - corner.y) * corner.heading.cos();
        if self.spent || side.abs() >= 4. || self.since.is_none_or(|since| then.t < since) {
            return true;
        }
        let (x, y) = then.car.ahead(corner.x, corner.y);
        let heading = then.car.heading + corner.heading;
        let new = Pose { x, y, heading };
        if self.car_left_of(&new) {
            return false;
        }
        self.seen.push_back((then.t, new, corner));
        let same: Vec<_> = self
            .seen
            .iter()
            .filter(|(_, old, _)| {
                let (along, left) = new.of(old.x, old.y);
                left.abs() < 0.6
                    && along.abs() < 1.5
                    && (old.heading - heading).abs() < 7_f64.to_radians()
            })
            .collect();
        if same.iter().map(|s| s.2.score).sum::<f64>() >= SEEN
            && self.seen.iter().any(|s| s.2.crossing >= CROSSING)
        {
            let median = |value: fn(&Pose) -> f64| {
                let mut all: Vec<_> = same.iter().map(|s| value(&s.1)).collect();
                all.sort_by(f64::total_cmp);
                (all[(all.len() - 1) / 2] + all[all.len() / 2]) / 2.
            };
            self.line = Some(Pose {
                x: median(|p| p.x),
                y: median(|p| p.y),
                heading: median(|p| p.heading),
            });
        }
        true
    }

    /// Whether a car that goes our way is left of `line`, by the middle of its places.
    fn car_left_of(&self, line: &Pose) -> bool {
        let mut cars = std::collections::BTreeMap::<u64, Vec<f64>>::new();
        for (_, id, (x, y)) in &self.ours {
            cars.entry(*id).or_default().push(line.of(*x, *y).1);
        }
        cars.values_mut().any(|left| {
            left.sort_by(f64::total_cmp);
            left.len() >= CAR_TIMES && left[left.len() / 2] > CAR_LEFT_M
        })
    }

    /// The left curvature to take away (0 or more) on this model frame.
    fn step(&mut self, input: &Step<'_>) -> f64 {
        let ok = [input.t, input.speed, input.yaw_rate, input.curvature]
            .iter()
            .chain(input.path.as_flattened())
            .all(|value| value.is_finite());
        let dt = self.since.map_or(0., |_| input.t - self.now.t);
        if !ok || !input.active || !(0. ..GAP_S).contains(&dt) {
            *self = Self::default();
            return 0.;
        }
        self.since.get_or_insert(input.t);
        self.now.t = input.t;
        self.now.path.clear();
        self.now.path.extend_from_slice(input.path);
        self.now.car.heading += input.yaw_rate * dt;
        let distance = input.speed * dt;
        (self.now.car.x, self.now.car.y) = self.now.car.ahead(distance, 0.);
        self.ours.retain(|car| input.t - car.0 < CAR_S);
        for car in input.cars {
            // The corner radar's speeds still hold our own turning.
            let x = car.x + FRONT_M;
            let (vx, vy) = (
                car.vx + input.speed - input.yaw_rate * car.y,
                car.vy + input.yaw_rate * x,
            );
            if OUR_WAY_DEG.contains(&car.heading.to_degrees())
                && CAR_M.contains(&car.x)
                && vx * car.heading.cos() + vy * car.heading.sin() > DRIVES
            {
                let place = self.now.car.ahead(x, car.y);
                self.ours.push_back((input.t, car.id, place));
            }
        }
        self.past.push_back(self.now.car.heading);
        let second_ago = if self.past.len() > 20 {
            self.past.pop_front()
        } else {
            self.past.front().copied()
        };
        if self.now.car.heading - second_ago.unwrap_or_default() < 2_f64.to_radians() {
            self.begun = self.now.car.heading;
            if self.line.is_none() && self.cut == 0. {
                (self.less, self.moved, self.spent) = (0., 0., false);
            }
        }
        self.looking = !self.spent
            && (self.now.car.heading - self.begun).to_degrees() > TURNED_DEG
            && SPEED.contains(&input.speed)
            && input.curvature > TURNING;
        self.refused = false;
        self.seen.retain(|seen| input.t - seen.0 < SEEN_S);

        let wanted = self
            .line
            .and_then(|line| self.limit(line, input, dt))
            .map_or(0., |limit| (input.curvature - limit.max(0.)).max(0.));
        self.cut += (wanted - self.cut).clamp(-RATE * dt, RATE * dt);
        // Never more than there is: that would steer right.
        self.cut = self.cut.min(input.curvature.max(0.));
        if self.cut > 0. {
            self.less += self.cut * distance;
            self.moved += self.less * distance;
            // With what the way back to the model's curvature still adds.
            let back = input.speed * self.cut / RATE;
            if self.moved + (self.less + self.cut * back / 3.) * back > MOVE_M {
                self.forget();
                self.spent = true;
            }
        }
        self.cut
    }

    fn forget(&mut self) {
        self.seen.clear();
        (self.line, self.over, self.limiting) = (None, 0., false);
    }

    /// How far `line` is left of our own right road edge, 2 m behind the bar or
    /// 6 m on, whichever is farther.
    fn lane(&self, line: &Pose, input: &Step<'_>) -> Option<f64> {
        let car = &self.now.car;
        let along = (line.of(car.x, car.y).0 + 6.).max(2.);
        let (x, y) = line.ahead(along, 0.);
        let (x, y) = car.of(x, y);
        let edge = at(input.edge, x - CAMERA_M)? + input.spread;
        Some((y - edge) * (line.heading - car.heading).cos())
    }

    /// The largest left curvature that stays right of `line`, once the path is over it.
    fn limit(&mut self, line: Pose, input: &Step<'_>, dt: f64) -> Option<f64> {
        if line.of(self.now.car.x, self.now.car.y).0 > LINE_M - 6. {
            self.forget();
            return None;
        }
        // No edge says nothing for us either.
        self.refused = !self.lane(&line, input).is_some_and(|room| room >= LANE_M);
        if self.refused {
            self.forget();
            return None;
        }
        let over = (4..20)
            .filter_map(|x| {
                let (x, y) = self.now.car.ahead(x.into(), self.now.path_at(x.into()));
                let (along, left) = line.of(x, y);
                (-1. ..=PATH_M)
                    .contains(&along)
                    .then_some(left + HALF_WIDTH_M)
            })
            .fold(f64::NEG_INFINITY, f64::max);
        self.over = (self.over + (over - OVER_M) * dt).max(0.);
        self.limiting |= self.over > OVER_MS;
        self.clear = if over > 0. { 0. } else { self.clear + dt };
        if self.clear > CLEAR_S {
            (self.over, self.limiting) = (0., false);
        }
        let turn = self.now.car.heading - line.heading;
        if !self.limiting || input.hand_left || turn.cos().abs() < 0.4 {
            return None;
        }
        (3..10)
            .filter_map(|i| {
                // The line straight to the left of a point ahead, and the arc to its right side.
                let x = f64::from(i) * 2.;
                let (px, py) = self.now.car.ahead(x, 0.);
                let y = -line.of(px, py).1 / turn.cos();
                let (px, py) = self.now.car.ahead(x, y);
                (-3. ..=LINE_M)
                    .contains(&line.of(px, py).0)
                    .then(|| 2. * (y - ROOM_M) / (x * x + y * y))
            })
            .reduce(f64::min)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Asphalt with a stop bar that ends at a yellow line 1 m to the left, 12 m
    /// ahead of the camera; `bar` and `crosswalk` from and to, metres left.
    fn road(bar: std::ops::Range<f32>, crosswalk: std::ops::Range<f32>) -> Road {
        Road(
            (0..PIXELS)
                .map(|cell| {
                    let x = 3.05 + (cell / COLS) as f32 * 0.1;
                    let y = 10.95 - (cell % COLS) as f32 * 0.1;
                    let stripe = (y / 0.9).rem_euclid(1.) < 0.5;
                    if (0.9..1.1).contains(&y) && x > 10. {
                        [130., 20.]
                    } else if bar.contains(&y) && (11.8..12.2).contains(&x)
                        || crosswalk.contains(&y) && (5. ..9.).contains(&x) && stripe
                    {
                        [180., 0.]
                    } else {
                        [80., 0.]
                    }
                })
                .collect(),
        )
    }

    /// A left turn at 6 m/s that straightens beside the line; the path goes on
    /// `drift` to the left, and straight on from frame `clear`.
    struct Turn {
        drift: f64,
        clear: usize,
        /// The left curvature the model asks for, 0 from frame `end`.
        curvature: f64,
        end: usize,
        /// The right road edge, metres left, and its spread.
        edge: [f64; 2],
        hand_left: bool,
        active: bool,
        corner: Option<Corner>,
        /// A car near ours, for the yaw rate of the moment.
        car: fn(f64) -> Option<Car>,
    }

    const TURN: Turn = Turn {
        drift: 2.5,
        clear: usize::MAX,
        curvature: 0.03,
        end: 80,
        edge: [-3.5, 1.],
        hand_left: false,
        active: true,
        corner: Some(Corner {
            score: 1.,
            x: 14.,
            y: 1.,
            heading: 0.,
            crossing: 0.3,
        }),
        car: |_| None,
    };

    impl Turn {
        /// The cuts, and how it ended.
        fn drive(&self) -> (Vec<f64>, State) {
            let mut state = State::default();
            let cuts = (0..self.end + 10)
                .map(|i| {
                    let drift = if i < self.clear { self.drift } else { -1. };
                    let path: Vec<_> = (0..12)
                        .map(|x| [f64::from(x) * 2., drift * f64::from(x) / 6.])
                        .collect();
                    // Falls faster than the cut is given back.
                    let curvature = if i < self.end { self.curvature } else { 0. };
                    let yaw_rate = if i < 60 { 0.4 } else { 0.05 };
                    let cut = state.step(&Step {
                        t: 100. + i as f64 * 0.05,
                        speed: 6.,
                        yaw_rate,
                        curvature,
                        path: &path,
                        edge: &[[0., self.edge[0]], [30., self.edge[0]]],
                        spread: self.edge[1],
                        cars: (self.car)(yaw_rate).as_slice(),
                        hand_left: self.hand_left,
                        active: self.active,
                    });
                    assert!((0. ..=curvature).contains(&cut), "never steers right");
                    if let (Some(corner), true) = (self.corner, i >= 60 && state.looking) {
                        let x = corner.x - (i - 60) as f64 * 0.3;
                        state.found(&state.now.clone(), Corner { x, ..corner });
                    }
                    cut
                })
                .collect();
            (cuts, state)
        }

        fn most(&self) -> f64 {
            self.drive().0.into_iter().fold(0., f64::max)
        }
    }

    #[test]
    fn a_stop_bar_that_ends_at_a_yellow_line_from_the_left_is_the_corner() {
        let corner = find(&road(1.1..5., 0. ..0.), 0.).unwrap();
        assert!((corner.x - 12. - CAMERA_M).abs() < 0.3, "{corner:?}");
        assert!(
            (corner.y - 1.).abs() < 0.2 && corner.heading.abs() < 0.02,
            "{corner:?}"
        );
        let corner = find(&road(1.1..5., -4. ..7.), 0.).unwrap();
        assert!(corner.crossing > 2. * CROSSING, "{corner:?}");
        // Our own stop bar, one across the whole road, none.
        assert_eq!(find(&road(-3. ..0.9, 0. ..0.), 0.), None);
        assert_eq!(find(&road(-5. ..5., 0. ..0.), 0.), None);
        assert_eq!(find(&road(0. ..0., 0. ..0.), 0.), None);
    }

    #[test]
    fn the_left_curvature_is_cut_only_when_the_path_goes_over_the_line() {
        assert!(TURN.most() > 0.01);
        assert_eq!(
            Turn {
                drift: -0.5,
                ..TURN
            }
            .most(),
            0.
        );
        assert_eq!(
            Turn {
                corner: None,
                ..TURN
            }
            .most(),
            0.
        );
        assert_eq!(
            Turn {
                active: false,
                ..TURN
            }
            .most(),
            0.
        );
    }

    #[test]
    fn a_yellow_kerb_line_on_our_right_is_not_the_centre_line() {
        // Our own next stop bar ends at it, and so looks like the corner.
        let bar = find(&road(1.1..4.6, 0. ..0.), 0.).unwrap();
        assert!(bar.crossing < CROSSING / 2., "{bar:?}");
        // The picture is enough, wherever the model sees the road edge.
        let corner = Some(Corner { x: 14., ..bar });
        assert_eq!(Turn { corner, ..TURN }.most(), 0.);
        // The road edge is enough, whatever the picture shows: near, uncertain, missing.
        for edge in [[0., 0.8], [-3.5, 3.], [f64::NAN, 1.], [-3.5, f64::NAN]] {
            assert_eq!(Turn { edge, ..TURN }.most(), 0., "{edge:?}");
        }
    }

    #[test]
    fn a_line_right_of_a_car_that_goes_our_way_is_not_the_centre_line() {
        /// 10 m ahead; the radar adds our own turning to its speed.
        fn car(y: f64, speed: f64, heading: f64, yaw_rate: f64) -> Option<Car> {
            Some(Car {
                id: 7,
                x: 10.,
                y,
                vx: speed - 6. + yaw_rate * y,
                vy: -yaw_rate * (10. + FRONT_M),
                heading,
            })
        }
        // 3 m left of the line, at our speed.
        let (cuts, state) = Turn {
            car: |yaw_rate| car(4., 6., 0., yaw_rate),
            ..TURN
        }
        .drive();
        assert!(state.seen.is_empty() && state.line.is_none());
        assert!(cuts.iter().all(|cut| *cut == 0.));
        // It comes towards us (and with a heading the radar does not know), stands,
        // or is right of the line.
        let others: [fn(f64) -> Option<Car>; 4] = [
            |yaw_rate| car(4., -6., -3.1, yaw_rate),
            |yaw_rate| car(4., -6., 0., yaw_rate),
            |yaw_rate| car(4., 0., 0., yaw_rate),
            |yaw_rate| car(-2., 6., 0., yaw_rate),
        ];
        for car in others {
            assert_eq!(Turn { car, ..TURN }.drive().0, TURN.drive().0);
        }
    }

    #[test]
    fn the_act_ends_when_the_path_is_clear_of_the_line() {
        let (cuts, state) = Turn { clear: 68, ..TURN }.drive();
        assert!(cuts[67] > 0.01 && TURN.drive().0[79] > 0.01);
        assert!(state.line.is_some() && !state.limiting);
        assert_eq!(cuts[79], 0.);
    }

    #[test]
    fn one_turn_moves_the_car_only_so_far_to_the_right() {
        let turn = Turn {
            curvature: 0.1,
            end: 130,
            corner: TURN.corner.map(|corner| Corner { x: 22., ..corner }),
            ..TURN
        };
        let (cuts, state) = turn.drive();
        let (mut heading, mut moved) = (0., 0.);
        for cut in cuts.iter().filter(|cut| **cut > 0.) {
            heading += cut * 0.3;
            moved += heading * 0.3;
        }
        assert!((MOVE_M - 0.5..MOVE_M + 0.2).contains(&moved), "{moved}");
        // The bar is still ahead.
        assert!(
            state.now.car.x > 0. && cuts[80] > 0.05 && cuts[110] == 0.,
            "{cuts:?}"
        );
    }

    #[test]
    fn left_steering_stays_while_the_driver_steers_left() {
        assert_eq!(
            Turn {
                hand_left: true,
                ..TURN
            }
            .most(),
            0.
        );
    }

    #[test]
    fn log_only_leaves_the_curvature_as_it_is() {
        for curvature in [-0.03, -0., 0., 0.01, 1e-300] {
            for cut in [0., 0.02] {
                let same = steered(curvature, cut, false);
                assert_eq!(same.to_bits(), f64::to_bits(curvature));
            }
            assert_eq!(steered(curvature, 0.02, true), curvature + 0.02);
            assert_eq!(
                steered(curvature, 0., true).to_bits(),
                f64::to_bits(curvature)
            );
        }
    }

    #[test]
    fn a_frame_out_of_time_starts_over() {
        for t in [99.95, 200., 100.] {
            let mut state = State::default();
            for t in [100., t, t + 0.05] {
                let cut = state.step(&Step {
                    t,
                    speed: 6.,
                    yaw_rate: 0.4,
                    curvature: 0.03,
                    path: &[[0., 0.], [10., 0.]],
                    edge: &[[0., -3.5], [30., -3.5]],
                    spread: 1.,
                    cars: &[],
                    hand_left: false,
                    active: true,
                });
                assert_eq!(cut, 0.);
            }
            // At most the last 0.05 s, never the gap.
            assert!((0. ..0.021).contains(&state.now.car.heading));
        }
    }

    #[test]
    fn every_turn_is_told_with_its_times_in_the_end() {
        let mut line = CentreLine::default();
        assert_eq!(line.report(), None);
        line.told.searches = 2;
        line.told.search = Duration::from_millis(90);
        line.told.age = 0.1;
        line.told.cut = 0.02;
        line.told.thrown = 3;
        let report = line.report().unwrap();
        assert!(report.contains("2 searches of 45.0 ms"), "{report}");
        assert!(report.contains("0.10 s, not seen") && report.contains("0.0200 1/m"));
        assert!(report.contains("3 finds right of a car"), "{report}");
        assert_eq!(report.contains("log only"), !STEER);
        assert_eq!(line.report(), None);
    }
}
