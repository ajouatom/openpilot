//! Lit blobs of a mask that is almost all zero. It gives OpenCV's
//! connectedComponentsWithStats (8-connected, no background entry) bit for bit and in its
//! order, but joins the lit runs of each row where OpenCV labels every pixel.
use openpilot_opencv_runtime::Component;

/// The mask value that is counted apart.
pub(crate) const RED: u8 = 2;

/// A lit run of one row, then the sum of the runs joined to it.
struct Run {
    joined: usize,
    /// Left, top, and past the right and the bottom.
    bounds: [i32; 4],
    area: i32,
    red: usize,
    sum: [u64; 2],
    /// OpenCV scans 2x2 blocks and numbers a blob by its first one.
    block: [i32; 2],
}

fn first(runs: &[Run], mut i: usize) -> usize {
    while runs[i].joined != i {
        i = runs[i].joined;
    }
    i
}

/// Each blob with its count of RED pixels.
pub(crate) fn components(mask: &[u8], width: usize) -> Vec<(Component, usize)> {
    let mut runs: Vec<Run> = Vec::new();
    let mut above = 0;
    for (y, row) in mask.chunks_exact(width).enumerate() {
        let here = runs.len();
        let mut x = 0;
        while x < width {
            if row[x] == 0 {
                x += if row[x..].starts_with(&[0; 16]) {
                    16
                } else {
                    1
                };
                continue;
            }
            let start = x;
            while x < width && row[x] != 0 {
                x += 1;
            }
            let (left, right, top, n) = (start as i32, x as i32, y as i32, x - start);
            let id = runs.len();
            runs.push(Run {
                joined: id,
                bounds: [left, top, right, top + 1],
                area: n as i32,
                red: row[start..x].iter().filter(|v| **v == RED).count(),
                sum: [((start + x - 1) * n / 2) as u64, (y * n) as u64],
                block: [top / 2, left / 2],
            });
            // Corners touch too.
            while above < here && runs[above].bounds[2] < left {
                above += 1;
            }
            for i in above..here {
                if runs[i].bounds[0] > right {
                    break;
                }
                let (a, b) = (first(&runs, i), first(&runs, id));
                runs[a.max(b)].joined = a.min(b);
            }
        }
        above = here;
    }
    for i in (0..runs.len()).rev() {
        let to = first(&runs, i);
        if to != i {
            // The first run of a blob is always the earlier one.
            let (left, right) = runs.split_at_mut(i);
            let (a, b) = (&mut left[to], &right[0]);
            for k in 0..2 {
                a.bounds[k] = a.bounds[k].min(b.bounds[k]);
                a.bounds[k + 2] = a.bounds[k + 2].max(b.bounds[k + 2]);
                a.sum[k] += b.sum[k];
            }
            a.area += b.area;
            a.red += b.red;
            a.block = a.block.min(b.block);
        }
    }
    let mut blobs: Vec<_> = runs
        .iter()
        .enumerate()
        .filter(|(i, r)| r.joined == *i)
        .map(|(_, r)| r)
        .collect();
    blobs.sort_by_key(|r| r.block);
    blobs
        .into_iter()
        .map(|r| {
            let [left, top, right, bottom] = r.bounds;
            let component = Component {
                bounds: [left, top, right - left, bottom - top],
                area: r.area,
                center: r.sum.map(|v| v as f64 / f64::from(r.area)),
            };
            (component, r.red)
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::detector::gray_view;
    use openpilot_opencv_runtime as cv;
    #[test]
    fn the_same_blobs_as_opencv_in_the_same_order() {
        cv::initialize(1).unwrap();
        let mut seed = 1_u64;
        let mut random = |n: u64| {
            seed = seed
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            (seed >> 33) % n
        };
        let mut blobs = 0;
        for round in 0..400 {
            // The two real sizes, and small ones for the row ends and odd rows.
            let (w, h) = match round % 40 {
                0 => (1098, 380),
                1 => (739, 335),
                _ => (random(70) as usize + 1, random(50) as usize + 1),
            };
            let lit = [2, 10, 30, 45, 60, 95][random(6) as usize];
            let mask: Vec<u8> = (0..w * h)
                .map(|_| u8::from(random(100) < lit) * (1 + random(2) as u8))
                .collect();
            let want =
                cv::connected_components(gray_view(&mask, w as u32, h as u32).unwrap()).unwrap();
            let mut red = vec![0; want.stats.len()];
            for (label, v) in want.labels.iter().zip(&mask) {
                red[*label as usize] += usize::from(*v == RED);
            }
            let got = components(&mask, w);
            assert_eq!(got.len() + 1, want.stats.len());
            for ((a, reds), (b, want_red)) in got.iter().zip(want.stats.iter().zip(red).skip(1)) {
                assert_eq!((a.bounds, a.area, *reds), (b.bounds, b.area, want_red));
                assert_eq!(a.center.map(f64::to_bits), b.center.map(f64::to_bits));
            }
            blobs += got.len();
        }
        assert!(blobs > 10_000);
    }
}
