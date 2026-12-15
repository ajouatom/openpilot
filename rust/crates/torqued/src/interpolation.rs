//! NumPy compiled_base.c interpolation search, including duplicate and unsorted inputs.
use std::collections::VecDeque;

fn search(key: f64, rows: &VecDeque<[f64; 3]>, previous: isize) -> isize {
    let len = rows.len();
    let x = |i: usize| rows[i][0];
    if key > x(len - 1) {
        return len as isize;
    }
    if key < x(0) {
        return -1;
    }
    if len <= 4 {
        let mut i = 1;
        while i < len && key >= x(i) {
            i += 1;
        }
        return i as isize - 1;
    }
    let guess = previous.max(1).min(len as isize - 3) as usize;
    let (mut low, mut high) = (0, len);
    if key < x(guess) {
        if key < x(guess - 1) {
            high = guess - 1;
            if guess > 8 && key >= x(guess - 8) {
                low = guess - 8;
            }
        } else {
            return guess as isize - 1;
        }
    } else if key < x(guess + 1) {
        return guess as isize;
    } else if key < x(guess + 2) {
        return guess as isize + 1;
    } else {
        low = guess + 2;
        if guess + 9 < len && key < x(guess + 8) {
            high = guess + 8;
        }
    }
    while low < high {
        let mid = low + ((high - low) >> 1);
        if key >= x(mid) {
            low = mid + 1;
        } else {
            high = mid;
        }
    }
    low as isize - 1
}

pub fn interpolator(rows: &VecDeque<[f64; 3]>, column: usize) -> impl FnMut(f64) -> f64 + '_ {
    let mut previous = 0;
    move |value: f64| {
        let Some(first) = rows.front() else {
            return f64::NAN;
        };
        if rows.len() == 1 {
            return first[column];
        }
        if value.is_nan() {
            return value;
        }
        previous = search(value, rows, previous);
        if previous < 0 {
            return first[column];
        }
        let i = (previous as usize).min(rows.len() - 1);
        let row = rows[i];
        if i == rows.len() - 1 || value == row[0] {
            return row[column];
        }
        let next = rows[i + 1];
        let slope = (next[column] - row[column]) / (next[0] - row[0]);
        let mut result = slope * (value - row[0]) + row[column];
        if result.is_nan() {
            result = slope * (value - next[0]) + next[column];
            if result.is_nan() && row[column] == next[column] {
                result = row[column];
            }
        }
        result
    }
}

pub fn engagement_times(time: f64, lag: f64) -> impl ExactSizeIterator<Item = f64> {
    let start = time - 2.;
    let length = ((time + lag - start) / 0.05).ceil() as usize;
    // NumPy fill uses the representable (start + step) - start increment.
    let delta = (start + 0.05) - start;
    (0..length).map(move |i| match i {
        0 => start,
        1 => start + 0.05,
        _ => start + i as f64 * delta,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn repeated_knots_and_endpoint_extension_follow_the_same_search() {
        let mut rows = VecDeque::with_capacity(5);
        for t in [-2., -1., 0., 1., 1., 2., 3.] {
            if rows.len() == 5 {
                rows.pop_front();
            }
            rows.push_back([t, t + 1., -t]);
        }
        rows[2][1] = 5.;
        let mut at = interpolator(&rows, 1);
        assert_eq!(at(-1.), 1.);
        assert_eq!(at(0.5), 1.5);
        assert_eq!(at(1.), 5.);
        assert_eq!(at(1.5), 4.);
        assert_eq!(at(7.), 4.);
        assert!(at(f64::NAN).is_nan());
        assert_eq!(at(0.), 1.);
    }

    #[test]
    fn engagement_grid_keeps_the_representable_time_step() {
        let start = 12_345.67;
        let mut times = engagement_times(start + 2., 0.);
        assert_eq!(times.len(), 40);
        assert_eq!(times.next(), Some(start));
        assert_eq!(times.next(), Some(start + 0.05));
        assert_eq!(times.last(), Some(start + 39. * ((start + 0.05) - start)));
    }
}
