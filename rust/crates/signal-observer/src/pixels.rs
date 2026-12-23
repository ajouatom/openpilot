use openpilot_opencv_runtime as cv;
use openpilot_plannerd::signal::statistics::{median, percentile};
use serde::{Deserialize, Serialize};
#[derive(Debug, Deserialize)]
pub struct Rgb {
    pub width: u32,
    pub height: u32,
    pub data: Vec<u8>,
}
impl Rgb {
    pub fn view(&self) -> Result<cv::ImageView<'_>, cv::Error> {
        cv::ImageView::new(
            &self.data,
            cv::ImageLayout::new(
                cv::Dimensions::new(self.width, self.height)?,
                cv::Format::Rgb,
            )?,
        )
    }
    pub fn crop(&self, b: [i32; 4]) -> Option<Self> {
        self.view().ok()?;
        let index = |v: i32, n: u32| {
            if v < 0 {
                (i64::from(n) + i64::from(v)).max(0) as u32
            } else {
                (v as u32).min(n)
            }
        };
        let [x1, y1, x2, y2] = [
            index(b[0], self.width),
            index(b[1], self.height),
            index(b[2], self.width),
            index(b[3], self.height),
        ];
        if x1 >= x2 || y1 >= y2 {
            return None;
        }
        let mut data = Vec::new();
        let stride = self.width as usize * 3;
        for y in y1..y2 {
            data.extend_from_slice(
                &self.data
                    [y as usize * stride + x1 as usize * 3..y as usize * stride + x2 as usize * 3],
            );
        }
        Some(Self {
            width: x2 - x1,
            height: y2 - y1,
            data,
        })
    }
}
#[derive(Clone, Debug, Serialize)]
pub struct Evidence {
    pub raw: &'static str,
    pub quality: f64,
    pub red_score: f64,
    pub green_score: f64,
    pub left_brightness: f64,
    pub right_brightness: f64,
}
impl Default for Evidence {
    fn default() -> Self {
        Self {
            raw: "unknown",
            quality: 0.,
            red_score: 0.,
            green_score: 0.,
            left_brightness: 0.,
            right_brightness: 0.,
        }
    }
}
pub fn dark_scene(rgb: &Rgb) -> Result<bool, cv::Error> {
    rgb.view()?;
    let end = (f64::from(rgb.height) * 0.55) as u32;
    if end == 0 {
        return Err(cv::Error::Contract("dark-scene sample has no rows"));
    }
    let crop = rgb
        .crop([0, 0, rgb.width as i32, end as i32])
        .ok_or(cv::Error::Contract("dark-scene sample is empty"))?;
    let gray = cv::rgb_to_gray(crop.view()?)?;
    histogram_dark(gray.view().data())
}
pub(crate) fn histogram_dark(pixels: &[u8]) -> Result<bool, cv::Error> {
    if pixels.is_empty() {
        return Err(cv::Error::Contract("dark-scene sample is empty"));
    }
    // Fast exact rank test. Only an interpolation straddling 45 can
    // require the grey values on both sides of the boundary.
    let rank = 0.7 * (pixels.len() - 1) as f64;
    let below: usize = pixels
        .chunks(65536)
        .map(|chunk| chunk.iter().map(|&p| u32::from(p <= 45)).sum::<u32>() as usize)
        .sum();
    if below > rank.ceil() as usize {
        return Ok(true);
    }
    if below <= rank.floor() as usize {
        return Ok(false);
    }
    let mut histogram = [0_usize; 256];
    for &p in pixels {
        histogram[p as usize] += 1;
    }
    let mut cumulative = 0;
    let mut lower = 0;
    let mut upper = 0;
    for (value, count) in histogram.iter().enumerate() {
        cumulative += count;
        if cumulative <= rank.floor() as usize {
            lower = value + 1;
        }
        if cumulative <= rank.ceil() as usize {
            upper = value + 1;
        }
    }
    Ok(lower as f64 + (upper - lower) as f64 * (rank - rank.floor()) <= 45.)
}
pub fn lamp_evidence(rgb: &Rgb, b: [i32; 4]) -> Result<Evidence, cv::Error> {
    lamp_evidence_with(rgb, b, false)
}
pub fn lamp_evidence_with(
    rgb: &Rgb,
    b: [i32; 4],
    conservative_green: bool,
) -> Result<Evidence, cv::Error> {
    rgb.view()?;
    let Some(patch) = rgb.crop(b) else {
        return Ok(Evidence::default());
    };
    let gray = cv::rgb_to_gray(patch.view()?)?;
    let hsv = cv::rgb_to_hsv(patch.view()?)?;
    let gray: Vec<_> = gray
        .view()
        .data()
        .iter()
        .map(|v| f64::from(*v) / 255.)
        .collect();
    let hsv = hsv.view().data();
    let (w, h) = (patch.width as usize, patch.height as usize);
    let background = median(&gray).ok_or(cv::Error::Contract("lamp patch has no pixels"))?;
    let mut scores = [0_f64; 2];
    let mut peaks = [0.; 2];
    for (which, xc) in [0.125, 0.875].into_iter().enumerate() {
        let mut mask = vec![0; w * h];
        let mut disk = Vec::new();
        for y in 0..h {
            for x in 0..w {
                let i = y * w + x;
                let (hue, sat, val) = (hsv[3 * i], hsv[3 * i + 1], hsv[3 * i + 2]);
                let color = if which == 0 {
                    (hue <= 12 || hue >= 170) && sat >= 90 && val >= 95
                } else {
                    (38..=if conservative_green { 90 } else { 105 }).contains(&hue)
                        && sat >= 65
                        && val >= 95
                };
                mask[i] = u8::from(
                    color
                        && x as f64 >= (xc - 0.13) * w as f64
                        && x as f64 <= (xc + 0.13) * w as f64
                        && y as f64 >= 0.15 * h as f64
                        && y as f64 <= 0.85 * h as f64,
                );
                if (x as f64 + 0.5 - xc * w as f64).powi(2)
                    + (y as f64 + 0.5 - 0.5 * h as f64).powi(2)
                    <= 1_f64.max(0.32 * h as f64).powi(2)
                {
                    disk.push(gray[i]);
                }
            }
        }
        let dims = cv::Dimensions::new(patch.width, patch.height)?;
        let input = cv::ImageView::new(&mask, cv::ImageLayout::new(dims, cv::Format::Gray)?)?;
        let components = cv::connected_components(input)?;
        for (index, c) in components.stats.iter().enumerate().skip(1) {
            let (_, _, width, height) = (c.bounds[0], c.bounds[1], c.bounds[2], c.bounds[3]);
            if c.area < 2 || !(0.4..=2.5).contains(&(f64::from(width) / f64::from(height.max(1)))) {
                continue;
            }
            let position = (1. - (c.center[0] / w as f64 - xc).abs() / 0.22).max(0.)
                * (1. - (c.center[1] / h as f64 - 0.5).abs() / 0.6).max(0.);
            let values: Vec<_> = components
                .labels
                .iter()
                .enumerate()
                .filter(|(_, label)| **label == index as i32)
                .map(|(i, _)| f64::from(hsv[3 * i + 2]))
                .collect();
            let strength = percentile(&values, 80.)
                .ok_or(cv::Error::Contract("component has no pixels"))?
                / 255.;
            let score = position
                * strength
                * (f64::from(c.area) / (2_f64.max((h * h) as f64 * 0.12))).min(1.);
            scores[which] = scores[which].max(score);
        }
        peaks[which] = (percentile(&disk, 85.)
            .ok_or(cv::Error::Contract("lamp disk has no pixels"))?
            - background)
            .max(0.);
    }
    let [red, green] = scores;
    Ok(Evidence {
        raw: if red >= 0.18 && green < 0.12 {
            "red"
        } else if green >= 0.18 && red < 0.12 {
            "green"
        } else {
            "unknown"
        },
        quality: red.max(green),
        red_score: red,
        green_score: green,
        left_brightness: peaks[0],
        right_brightness: peaks[1],
    })
}

/// A lit red lamp left of the green end of a box: a red with the left-turn
/// arrow. The overexposed lamp is white, so lamp_evidence finds no red in it;
/// its halo is. Close to the light the box holds only a part of the arrow and
/// the lamp is up to three box heights away; the next signal head starts at
/// about four. A brake light's haze over the rows stays under 130.
/// Standing boxes of the 12-14..12-22 replays: at least 0.38 of the squared
/// box height on all 682 such boxes, at most 0.13 on 99.9 % of 5607 others.
pub fn red_beside(rgb: &Rgb, [x1, y1, x2, y2]: [i32; 4]) -> bool {
    let h = y2 - y1;
    let left = [
        (x1 - 3 * h).max(0),
        y1.max(0),
        (x1 + (x2 - x1) * 35 / 100).min(rgb.width as i32),
        y2.min(rgb.height as i32),
    ];
    // In the same row: the high brake light of the car ahead shines up from below a far
    // green lamp and made it a red (12-14 20:40, route 3f segment 8).
    let (halo, off) = red_halo(rgb, left);
    halo * 4 >= h * h && 4 * off.abs() <= halo * h
}

/// A lit red lamp against the brick, soil and yellow signal housings in sunlight that the
/// hue test takes for one. In the reddest twentieth of the box's left half red exceeds
/// both other colours by 60, and by 80 where green exceeds blue: a red LED has none.
/// In 25 city drives (12-14..12-22) 15 of 22062 pictures of 471 red signals fail, never
/// three in a row. With MIN_RED_DEG_PER_PX it takes 90 of 152 wrong reds.
pub fn deep_red(rgb: &Rgb, [x1, y1, x2, y2]: [i32; 4]) -> bool {
    let Some(half) = rgb.crop([x1.max(0), y1.max(0), (x1 + x2) / 2, y2]) else {
        return false;
    };
    let mut pixels: Vec<_> = half
        .data
        .chunks_exact(3)
        .map(|p| {
            let [r, g, b] = [p[0], p[1], p[2]].map(i32::from);
            (r - g.max(b), b - g)
        })
        .collect();
    let top = (pixels.len() / 20).max(3).min(pixels.len());
    pixels.sort_unstable_by(|a, b| b.cmp(a));
    let sum = |f: fn(&(i32, i32)) -> i32| pixels[..top].iter().map(f).sum::<i32>() / top as i32;
    let (excess, blue) = (sum(|p| p.0), sum(|p| p.1));
    excess >= 80 || excess >= 60 && blue >= -10
}

/// A second red lamp, as bright, behind a dark gap in the same row. A signal head has one
/// red; the high brake light of a car close ahead (12-21 12:53) and LED signs have several.
/// Of the lamps `deep_red` was measured on it takes 12 more wrong ones and no signal (36
/// pictures of 22062); a gap of only 0.6 of the brightness would cost 3 signals, whose own
/// LEDs show by day.
pub fn red_row(rgb: &Rgb, [x1, y1, x2, y2]: [i32; 4]) -> bool {
    let h = y2 - y1;
    let left = (x1 - h).max(0);
    let Some(row) = rgb.crop([left, y1 + h / 4, x2 + 2 * h, y2 - h / 4]) else {
        return false;
    };
    let width = row.width as usize;
    // The brightest pixel of each column, and its most red over the other colours.
    let light = |p: [i32; 3]| p.iter().sum::<i32>();
    let columns: Vec<_> = (0..width)
        .map(|x| {
            let lines = row.data.chunks_exact(3 * width);
            lines.fold(([0; 3], 0), |(top, red), line| {
                let p = [0, 1, 2].map(|c| i32::from(line[3 * x + c]));
                let top = if light(p) > light(top) { p } else { top };
                (top, red.max(p[0] - p[1].max(p[2])))
            })
        })
        .collect();
    let sum = |i: usize| light(columns[i].0);
    let halo = (h / 5).max(1) as usize;
    // An overexposed lamp is white with a red halo; the left arrow is greener than red, and
    // the yellow after it has little blue.
    let lit = |i: usize| {
        let [r, g, b] = columns[i].0;
        let near = &columns[i.saturating_sub(halo)..(i + halo + 1).min(width)];
        r >= 180 && r >= g && g - b < 60 && near.iter().any(|c| c.1 >= 60)
    };
    let from = (x1 - left) as usize;
    let Some(own) = (from..(from + h as usize / 2 + 1).min(width))
        .filter(|&i| lit(i))
        .min_by_key(|&i| -sum(i))
    else {
        return false;
    };
    [1, -1].into_iter().any(|side| {
        let mut low = sum(own);
        (1..=h * 8 / 5)
            .map_while(|d| Some((d, usize::try_from(own as i32 + side * d).ok()?)))
            .take_while(|&(_, i)| i < width)
            .any(|(d, i)| {
                low = low.min(sum(i));
                let dark = 2 * low <= sum(i).min(sum(own));
                2 * d >= h && dark && lit(i) && 5 * sum(i) >= 3 * sum(own)
            })
    })
}

/// Pixels of a lit red lamp's halo (the overexposed lamp itself is white), and how far
/// they lie under the middle row of `area`, summed.
fn red_halo(rgb: &Rgb, area: [i32; 4]) -> (i32, i32) {
    let Some(patch) = rgb.crop(area) else {
        return (0, 0);
    };
    let (width, height) = (patch.width as usize, patch.height as i32);
    let (mut halo, mut twice) = (0, 0);
    for (i, p) in patch.data.chunks_exact(3).enumerate() {
        let [r, g, b] = [p[0], p[1], p[2]].map(i32::from);
        if r >= 130 && 5 * g <= 2 * r && 5 * b <= 3 * r {
            halo += 1;
            twice += 2 * (i / width) as i32 + 1 - height;
        }
    }
    (halo, twice / 2)
}

/// A lit left arrow in the box of a red lamp: the green arrow of a four-lamp head,
/// about two lamp widths right of the red.
/// Red lamps at standstill in 114 videos (12-20..12-23) and on the city drives of
/// 12-14..12-21, day and night, looked at one by one: every arrow has 0.08 or more of
/// the squared box height, by day as dark as (25, 85, 62). Of the others only LED
/// signs came near, for moments, and a red that has just turned green.
/// `red`: lamp_evidence reads the box as red. A box followed only by its image may hold
/// the green that came after the red (12-23 route 6f segment 36), so there the halo of
/// the red lamp has to show.
pub fn arrow_beside(rgb: &Rgb, [x1, y1, x2, y2]: [i32; 4], red: bool) -> bool {
    let h = y2 - y1;
    let lamp = [
        (x1 - h / 2).max(0),
        y1.max(0),
        x1 + (x2 - x1) * 42 / 100,
        y2,
    ];
    if !red && red_halo(rgb, lamp).0 * 20 < h * h {
        return false;
    }
    let from = (x1 + (x2 - x1) * 42 / 100).max(0);
    let to = (x2 + h / 2).min(rgb.width as i32);
    let Some(patch) = rgb.crop([from, y1.max(0), to, y2.min(rgb.height as i32)]) else {
        return false;
    };
    let (mut n, mut sum, mut left, mut right) = (0, [0; 2], i32::MAX, 0);
    for (i, p) in patch.data.chunks_exact(3).enumerate() {
        let [r, g, b] = [p[0], p[1], p[2]].map(i32::from);
        if g >= 60 && g - r >= 25 && 5 * b >= 3 * g && b <= g + 25 {
            let (x, y) = (
                (i % patch.width as usize) as i32,
                (i / patch.width as usize) as i32,
            );
            n += 1;
            sum = [sum[0] + x, sum[1] + y];
            left = left.min(x);
            right = right.max(x);
        }
    }
    // twice the distance of the arrow's centre from the box's middle row
    let off = 2 * (sum[1] + n * y1.max(0)) - n * (y1 + y2 - 1);
    15 * n >= h * h
        && 5 * off.abs() <= 2 * n * h
        && 100 * (right - left + 1) >= 35 * h
        && sum[0] + n * from <= n * x2
}

pub fn illuminated_green(rgb: &Rgb, b: [i32; 4]) -> Result<bool, cv::Error> {
    rgb.view()?;
    let Some(patch) = rgb.crop(b) else {
        return Ok(false);
    };
    let (w, h) = (patch.width as usize, patch.height as usize);
    let mut mask = vec![0; w * h];
    let mut housing_g = Vec::new();
    let mut housing_diff = Vec::new();
    for y in 0..h {
        for x in 0..w {
            let i = y * w + x;
            let (r, g, b) = (
                f64::from(patch.data[3 * i]),
                f64::from(patch.data[3 * i + 1]),
                f64::from(patch.data[3 * i + 2]),
            );
            let row = y as f64 >= 0.18 * h as f64 && (y as f64) < 0.82 * h as f64;
            mask[i] = u8::from(
                x as f64 >= 0.70 * w as f64
                    && (x as f64) < 0.97 * w as f64
                    && row
                    && g >= 70.
                    && g - r >= 30.
                    && g >= 0.9 * b
                    && (g >= 0.98 * b || g - r >= 60.),
            );
            if x as f64 >= 0.35 * w as f64 && (x as f64) < 0.70 * w as f64 && row {
                housing_g.push(g);
                housing_diff.push(g - r);
            }
        }
    }
    let dims = cv::Dimensions::new(patch.width, patch.height)?;
    let input = cv::ImageView::new(&mask, cv::ImageLayout::new(dims, cv::Format::Gray)?)?;
    let components = cv::connected_components(input)?;
    if housing_g.is_empty() {
        return Ok(false);
    }
    let base_g = median(&housing_g).ok_or(cv::Error::Contract("housing has no samples"))?;
    let base_diff = median(&housing_diff).ok_or(cv::Error::Contract("housing has no samples"))?;
    for (index, c) in components.stats.iter().enumerate().skip(1) {
        if c.area < 2
            || !(0.4..=2.5).contains(&(f64::from(c.bounds[2]) / f64::from(c.bounds[3].max(1))))
        {
            continue;
        }
        let mut green = Vec::new();
        let mut difference = Vec::new();
        for (i, label) in components.labels.iter().enumerate() {
            if *label == index as i32 {
                let g = f64::from(patch.data[3 * i + 1]);
                green.push(g);
                difference.push(g - f64::from(patch.data[3 * i]));
            }
        }
        if percentile(&green, 80.).is_some_and(|v| v - base_g >= 18.)
            && percentile(&difference, 80.).is_some_and(|v| v - base_diff >= 12.)
        {
            return Ok(true);
        }
    }
    Ok(false)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn a_red_lamp_beside_is_told_from_haze_other_heads_and_white_light() {
        // a box 8 px high; the light is 6 px wide and starts at `x`
        let beside = |x: usize, colour: [u8; 3]| {
            let mut data = vec![0; 120 * 60 * 3];
            for y in 20..28 {
                for i in x..x + 6 {
                    data[(y * 120 + i) * 3..][..3].copy_from_slice(&colour);
                }
            }
            let rgb = Rgb {
                width: 120,
                height: 60,
                data,
            };
            red_beside(&rgb, [60, 20, 92, 28])
        };
        let red = [230, 10, 30];
        assert!(beside(62, red), "in the box");
        assert!(beside(37, red), "a close light: 23 px = 2.9 heights");
        assert!(!beside(28, red), "the next signal head, 4 heights");
        assert!(!beside(45, [120, 5, 10]), "a brake light's haze");
        assert!(!beside(45, [255, 255, 255]), "a street light");
        assert!(!beside(80, red), "right of the lamp's place");
    }

    #[test]
    fn percentile_boundary_includes_ties_and_interpolation() {
        for n in 1..=101 {
            for right in [45, 46, 52, 255] {
                for left in [0, 44, 45] {
                    let rank = 0.7 * (n - 1) as f64;
                    let cut = rank.floor() as usize;
                    for count in [cut, cut + 1, (cut + 2).min(n)] {
                        let mut pixels = vec![right; n];
                        pixels[..count].fill(left);
                        let lo = f64::from(pixels[cut]);
                        let hi = f64::from(pixels[rank.ceil() as usize]);
                        let want = lo + (hi - lo) * (rank - rank.floor()) <= 45.;
                        assert_eq!(histogram_dark(&pixels).unwrap(), want);
                    }
                }
            }
        }
    }

    #[test]
    fn a_wall_in_the_sun_is_no_red_lamp() {
        cv::initialize(1).unwrap();
        let picture = |data: &[u8], width: u32, height: u32| Rgb {
            width,
            height,
            data: data.to_vec(),
        };
        // 12-18 09:07, read as a red for a minute; its box is 3 and 2 px in.
        let wall = picture(include_bytes!("../fixtures/wall_day_30x16.rgb"), 30, 16);
        assert_eq!(lamp_evidence(&wall, [3, 2, 27, 14]).unwrap().raw, "red");
        assert!(!deep_red(&wall, [3, 2, 27, 14]));
        // 12-15 11:51: a yellow housing, its green lit; read as a red as well.
        let paint = picture(
            include_bytes!("../fixtures/yellow_housing_26x14.rgb"),
            26,
            14,
        );
        assert_eq!(lamp_evidence(&paint, [3, 2, 23, 12]).unwrap().raw, "red");
        assert!(!deep_red(&paint, [3, 2, 23, 12]));
        let day = include_bytes!("../fixtures/red_arrow_day_41x18.rgb");
        assert!(deep_red(&picture(day, 41, 18), [3, 2, 31, 16]));
        let night = include_bytes!("../fixtures/red_night_66x28.rgb");
        assert!(deep_red(&picture(night, 66, 28), [3, 2, 51, 26]));
        assert!(!deep_red(&wall, [40, 2, 60, 14]), "outside the picture");
    }

    #[test]
    fn several_reds_in_a_row_are_no_signal() {
        let picture = |data: &[u8], width: u32, height: u32| Rgb {
            width,
            height,
            data: data.to_vec(),
        };
        // The box on one LED of a high brake light, its height and more left around it.
        let brake = picture(include_bytes!("../fixtures/brake_light_60x16.rgb"), 60, 16);
        assert!(red_row(&brake, [12, 2, 36, 14]));
        assert!(deep_red(&brake, [12, 2, 36, 14]));
        // One LED alone, the others out.
        let mut one = picture(&brake.data, 60, 16);
        for line in one.data.chunks_exact_mut(3 * 60) {
            line[..3 * 12].fill(20);
            line[3 * 20..].fill(20);
        }
        assert!(!red_row(&one, [12, 2, 36, 14]));
        // 12-19 08:54: the yellow of the left arrow beside the red.
        let yellow = include_bytes!("../fixtures/red_yellow_day_60x16.rgb");
        assert!(!red_row(&picture(yellow, 60, 16), [12, 2, 36, 14]));
        // A signal's red alone and with the left arrow, by night and by day.
        let night = include_bytes!("../fixtures/red_night_66x28.rgb");
        assert!(!red_row(&picture(night, 66, 28), [3, 2, 51, 26]));
        let arrow = include_bytes!("../fixtures/red_arrow_night_56x24.rgb");
        assert!(!red_row(&picture(arrow, 56, 24), [3, 2, 43, 22]));
        let day = include_bytes!("../fixtures/red_arrow_day_41x18.rgb");
        assert!(!red_row(&picture(day, 41, 18), [3, 2, 31, 16]));
    }

    /// Heads cut out of the drives of 12-21 and 12-22, their box 3 and 2 px in.
    #[test]
    fn the_left_arrow_is_found_beside_a_red_and_nowhere_else() {
        let head = |data: &[u8], width: u32, height: u32| Rgb {
            width,
            height,
            data: data.to_vec(),
        };
        let night = head(
            include_bytes!("../fixtures/red_arrow_night_56x24.rgb"),
            56,
            24,
        );
        let day = head(
            include_bytes!("../fixtures/red_arrow_day_41x18.rgb"),
            41,
            18,
        );
        let red = head(include_bytes!("../fixtures/red_night_66x28.rgb"), 66, 28);
        let sign = head(include_bytes!("../fixtures/led_sign_26x12.rgb"), 26, 12);
        let night_box = [3, 2, 43, 22];
        assert!(arrow_beside(&night, night_box, true));
        assert!(arrow_beside(&day, [3, 2, 31, 16], true));
        assert!(!arrow_beside(&red, [3, 2, 51, 26], true));
        assert!(!arrow_beside(&sign, [3, 2, 19, 10], true), "an LED sign");
        // The arrow in another row, dark, red like the lamp, or outside the picture.
        assert!(!arrow_beside(&night, [3, 12, 43, 24], true));
        assert!(!arrow_beside(&night, [90, 2, 130, 22], true));
        let change = |f: fn([u8; 3]) -> [u8; 3]| {
            let mut other = Rgb {
                width: 56,
                height: 24,
                data: night.data.clone(),
            };
            for p in other.data.chunks_exact_mut(3) {
                let new = f([p[0], p[1], p[2]]);
                p.copy_from_slice(&new);
            }
            other
        };
        let dark = change(|[r, g, b]| [r, g / 4, b / 4]);
        assert!(!arrow_beside(&dark, night_box, true));
        assert!(!arrow_beside(
            &change(|[r, g, b]| [g, r, b]),
            night_box,
            true
        ));
        // Followed by its image only: the red lamp has to be lit as well.
        assert!(arrow_beside(&night, night_box, false));
        let mut green = change(|p| p);
        for row in green.data.chunks_exact_mut(3 * 56) {
            row[..3 * 20].fill(15);
        }
        assert!(arrow_beside(&green, night_box, true));
        assert!(!arrow_beside(&green, night_box, false));
    }
}
