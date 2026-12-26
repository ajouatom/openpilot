//! 디버그 그래프가 기억하는 최근 값. 화면이 그려진 횟수가 아니라 시각으로 20 Hz 칸을 나눠 쌓는다.

use arrayvec::ArrayVec;
use model::Device;

use crate::Ui;

const RATE: f64 = 20.0;
const CAPACITY: usize = 400;
/// 이만큼까지 건너뛴 칸은 지금 값으로 잇는다. 더 길면 비워 선을 끊는다.
const BRIDGED: usize = 4;
/// 위아래 눈금이 가질 수 있는 값. 0 에서 멀어지는 쪽으로 고른다
const STEPS: [f32; 14] =
    [2.0, 3.0, 5.0, 10.0, 15.0, 20.0, 30.0, 50.0, 75.0, 100.0, 150.0, 200.0, 300.0, 500.0];
/// 이만큼 남아야 눈금을 줄인다. 경계에서 눈금이 오가지 않는다.
const SHRINK: f32 = 1.1;

pub(super) type Sample = [Option<f32>; 3];
/// 묶은 값들. `(몇 칸 전, 값)`이고 끊긴 곳은 비어 있다
pub(super) type Points = ArrayVec<Option<(f32, f32)>, 160>;

/// 기억하는 칸 수. C3 는 20초, C4 는 15초다.
pub(super) const fn length(device: Device) -> usize {
    match device {
        Device::C3 => CAPACITY,
        Device::C4 => 300,
    }
}

/// 점 하나로 묶는 칸 수. 점이 px 보다 촘촘하면 선이 뭉개진다.
const fn group(device: Device) -> usize {
    match device {
        Device::C3 => 3,
        Device::C4 => 4,
    }
}

#[derive(Debug, Default)]
pub(super) struct Trace {
    mode: i32,
    samples: ArrayVec<Sample, CAPACITY>,
    /// 가장 오래된 값. 다 차기 전에는 0 이다
    oldest: usize,
    pushed: usize,
    /// 마지막 칸의 시각
    time: Option<f64>,
    /// 0 에서 위아래 눈금까지
    pub above: f32,
    pub below: f32,
}

impl Trace {
    /// 이번 화면의 값을 쌓는다. 같은 칸에서 다시 불리면 그대로다. 그래프가 바뀌었으면 참이다.
    pub fn follow(&mut self, ui: &Ui<'_>) -> bool {
        let sample = ui.now.plot.unwrap_or_default();
        let changed = sample.mode != self.mode;
        if changed {
            *self = Self { mode: sample.mode, ..Self::default() };
        }
        if sample.mode == 0 {
            return changed;
        }
        let length = length(ui.device);
        let steps = self.time.map_or(1.0, |time| ((ui.time - time) * RATE + 0.5).floor());
        if steps == 0.0 {
            return changed;
        }
        if (0.0..length as f64).contains(&steps) {
            self.time = Some(self.time.map_or(ui.time, |time| time + steps / RATE));
        } else {
            // 되감았거나 기억보다 오래 쉬었다.
            *self = Self { mode: self.mode, time: Some(ui.time), ..Self::default() };
        }
        let missed = if self.pushed == 0 { 0 } else { steps as usize - 1 };
        let between = if missed <= BRIDGED { sample.values } else { Sample::default() };
        for _ in 0..missed {
            self.push(between, length);
        }
        self.push(sample.values, length);
        self.rescale();
        changed
    }

    fn push(&mut self, sample: Sample, length: usize) {
        if self.samples.len() < length {
            self.samples.push(sample);
        } else {
            self.samples[self.oldest] = sample;
            self.oldest = (self.oldest + 1) % length;
        }
        self.pushed += 1;
    }

    fn rescale(&mut self) {
        let (mut above, mut below) = (0.0_f32, 0.0_f32);
        for value in self.iter().flatten().flatten() {
            (above, below) = (above.max(*value), below.max(-value));
        }
        self.above = settle(self.above, above);
        self.below = settle(self.below, below);
    }

    /// 오래된 것부터.
    pub fn iter(&self) -> impl Iterator<Item = &Sample> {
        let (newer, older) = self.samples.split_at(self.oldest);
        older.iter().chain(newer)
    }

    pub fn last(&self) -> Sample {
        self.iter().last().copied().unwrap_or_default()
    }

    /// 한 줄의 점들. 묶는 자리가 값과 함께 흘러가므로 선이 떨리지 않는다. 마지막 점은 늘 지금 값이다.
    pub fn points(&self, line: usize, device: Device) -> Points {
        let (group, count) = (group(device), self.samples.len());
        let first = self.pushed - count;
        let mut points = Points::new();
        let (mut age, mut sum, mut known) = (0.0, 0.0, 0.0);
        for (at, sample) in self.iter().enumerate() {
            if let Some(value) = sample[line] {
                (age, sum, known) = (age + (count - 1 - at) as f32, sum + value, known + 1.0);
            }
            if (first + at + 1).is_multiple_of(group) {
                points.push((known > 0.0).then(|| (age / known, sum / known)));
                (age, sum, known) = (0.0, 0.0, 0.0);
            }
        }
        points.push(self.last()[line].map(|value| (0.0, value)));
        points
    }
}

/// 벗어나면 바로 넓히고, 넉넉히 남을 때만 좁힌다.
fn settle(now: f32, need: f32) -> f32 {
    let fit = |need: f32| STEPS.into_iter().find(|step| need <= *step).unwrap_or(need.ceil());
    if now < need || now == 0.0 { fit(need) } else { now.min(fit(need * SHRINK)) }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ui::testing::{fonts, ui};
    use model::{PlotSample, UiSnapshot};

    fn sample(mode: i32, value: Option<f32>) -> UiSnapshot {
        UiSnapshot { plot: Some(PlotSample { mode, values: [value, None, None] }), ..UiSnapshot::default() }
    }

    /// 시각마다 값을 하나씩 넣는다.
    fn run(trace: &mut Trace, device: Device, frames: impl IntoIterator<Item = (f64, UiSnapshot)>) {
        let fonts = fonts();
        for (time, now) in frames {
            trace.follow(&ui(&now, device, time, &fonts));
        }
    }

    fn first_line(trace: &Trace) -> Vec<Option<f32>> {
        trace.iter().map(|sample| sample[0]).collect()
    }

    #[test]
    fn composing_twice_keeps_one_value() {
        let mut trace = Trace::default();
        let frames = (0..10).flat_map(|i| {
            let (time, now) = (f64::from(i) * 0.05, sample(1, Some(i as f32)));
            [(time, now.clone()), (time + 0.008, now)]
        });
        run(&mut trace, Device::C3, frames);
        assert_eq!(first_line(&trace), (0..10).map(|i| Some(i as f32)).collect::<Vec<_>>());
    }

    #[test]
    fn the_oldest_value_leaves_when_it_is_full() {
        for device in [Device::C3, Device::C4] {
            let (mut trace, length) = (Trace::default(), length(device));
            let total = length + 7;
            run(&mut trace, device, (0..total).map(|i| (i as f64 * 0.05, sample(1, Some(i as f32)))));
            assert_eq!(first_line(&trace), (7..total).map(|i| Some(i as f32)).collect::<Vec<_>>());
            let points = trace.points(0, device);
            assert_eq!(points.last(), Some(&Some((0.0, (total - 1) as f32))));
            // 값은 한 칸에 1씩 늘었으므로 어디서 묶었든 나이와 값이 맞아야 한다.
            let newest = (total - 1) as f32;
            assert!(points.iter().flatten().all(|(age, value)| (age + value - newest).abs() < 0.01));
        }
    }

    #[test]
    fn another_graph_starts_empty() {
        let mut trace = Trace::default();
        run(&mut trace, Device::C3, (0..5).map(|i| (f64::from(i) * 0.05, sample(1, Some(40.0)))));
        run(&mut trace, Device::C3, [(0.25, sample(2, Some(1.0)))]);
        assert_eq!((first_line(&trace), trace.above), (vec![Some(1.0)], 2.0));
        run(&mut trace, Device::C3, [(0.3, UiSnapshot::default())]);
        assert_eq!((trace.samples.len(), trace.time), (0, None));
    }

    #[test]
    fn a_short_stall_is_bridged_and_a_long_one_is_not() {
        let mut trace = Trace::default();
        let at = |time, value| (time, sample(1, Some(value)));
        run(&mut trace, Device::C3, [at(0.0, 1.0), at(0.15, 2.0), at(1.15, 3.0)]);
        let values = first_line(&trace);
        assert_eq!(values[..4], [1.0, 2.0, 2.0, 2.0].map(Some));
        assert_eq!((values.len(), values[4..23].iter().flatten().count(), values[23]), (24, 0, Some(3.0)));
        run(&mut trace, Device::C3, [at(100.0, 4.0)]);
        assert_eq!(first_line(&trace), [Some(4.0)]);
        run(&mut trace, Device::C3, [at(5.0, 5.0)]);
        assert_eq!(first_line(&trace), [Some(5.0)], "되감으면 새로 시작한다");
    }

    #[test]
    fn unknown_values_break_the_line() {
        let mut trace = Trace::default();
        let value = |i| if (30..60).contains(&i) { None } else { Some(1.0) };
        run(&mut trace, Device::C3, (0..90).map(|i| (f64::from(i) * 0.05, sample(1, value(i)))));
        let points = trace.points(0, Device::C3);
        assert_eq!(points.split(Option::is_none).filter(|run| !run.is_empty()).count(), 2);
        assert!(trace.points(1, Device::C3).iter().all(Option::is_none));
    }

    #[test]
    fn the_scale_grows_at_once_and_shrinks_with_room() {
        assert_eq!(settle(0.0, 0.0), 2.0);
        assert_eq!(settle(2.0, 2.4), 3.0);
        assert_eq!(settle(3.0, 1.9), 3.0, "2 에 바짝 붙어 있다");
        assert_eq!(settle(3.0, 1.7), 2.0);
        assert_eq!(settle(2.0, 1.95), 2.0);
        assert_eq!(settle(500.0, 812.3), 813.0);
    }
}
