//! Distinct radar publications provide the motion evidence for unlocking a slot.

use super::{elapsed, median, sign, Aligned, Detection, Reference};
use std::collections::VecDeque;

#[derive(Clone, Copy)]
pub(super) struct Sample {
    pub stamp: i64,
    pub raw: f64,
    pub aligned: f64,
    filtered: f64,
    inside: bool,
}

impl Sample {
    fn net(self, last: Self) -> [f64; 2] {
        [last.raw - self.raw, last.aligned - self.aligned]
    }
}

fn prune<T>(history: &mut VecDeque<T>, stamp: i64, window: i64, time: impl Fn(&T) -> i64) {
    while history
        .get(1)
        .is_some_and(|sample| stamp - time(sample) >= window)
    {
        history.pop_front();
    }
}

fn coherent(samples: &[Sample], track: impl Fn(f64) -> bool, largest: f64) -> Option<f64> {
    let first = *samples.first()?;
    let last = *samples.last()?;
    let recent = samples
        .iter()
        .filter(|s| last.stamp - s.stamp <= 20)
        .collect::<Vec<_>>();
    if recent.len() < 3 || last.stamp - recent[0].stamp < 10 {
        return None;
    }
    let recent_net = recent[0].net(last);
    let threshold = 0.04f64.max(0.15 * elapsed(last.stamp, recent[0].stamp));
    let net = first.net(last);
    if net[0] * net[1] <= 0. {
        return None;
    }
    (0..2)
        .all(|axis| {
            let value = net[axis].abs();
            let mut sum = 0.;
            let mut max = 0f64;
            for pair in samples.windows(2) {
                let step = pair[0].net(pair[1])[axis].abs();
                sum += step;
                max = max.max(step);
            }
            recent_net[axis] * net[axis] > 0.
                && recent_net[axis].abs() >= threshold
                && track(value)
                && value >= 0.8 * sum
                && max <= largest * value
        })
        .then_some(net[1])
}

fn settled(samples: &[Sample], common: bool) -> bool {
    if samples.len() < 5 {
        return false;
    }
    let span = samples.last().unwrap().stamp - samples[0].stamp;
    if span < 100 {
        return false;
    }
    let edge = (samples.len() / 3).max(2);
    let trim = (samples.len() / 10).max(1);
    let trend = |read: fn(&Sample) -> f64| {
        median(samples[samples.len() - edge..].iter().map(read).collect())
            - median(samples[..edge].iter().map(read).collect())
    };
    let raw = trend(|s| s.raw);
    let aligned = trend(|s| s.aligned);
    let speed = span as f64 * 0.001;
    let trending = raw.abs().min(aligned.abs()) > speed;
    let mut filtered = samples.iter().map(|s| s.filtered).collect::<Vec<_>>();
    filtered.sort_by(f64::total_cmp);
    let stable = filtered[filtered.len() - trim - 1] - filtered[trim]
        <= if common { 0.35 } else { 0.2 }
        && trend(|s| s.filtered).abs() <= speed;
    (stable || raw * aligned < 0. && trending)
        && !(raw * aligned > 0. && trending)
        && samples.iter().filter(|s| s.inside).count() * 5 >= samples.len() * 4
}

#[derive(Default)]
pub(super) struct Movement {
    pub unlock: bool,
    pub relock: bool,
    pub speed: Option<f64>,
    pub use_aligned: bool,
    pub hold: bool,
}

#[derive(Default)]
pub(super) struct Motion {
    stamp: Option<i64>,
    ordinary: VecDeque<Sample>,
    fast: VecDeque<Sample>,
    pub(crate) settling: VecDeque<Sample>,
    lane_history: VecDeque<Sample>,
    transit: bool,
    transit_left: bool,
    last_transit: Option<i64>,
    fast_speed: Option<f64>,
    ff_frame: Option<i64>,
    inward: Option<i64>,
    raw: VecDeque<(i64, f64)>,
    drift: VecDeque<(i64, f64)>,
    hold: VecDeque<(i64, f64)>,
    jumped: bool,
}

impl Motion {
    pub(super) fn change_reference(&mut self, reference_changed: bool) {
        self.ordinary.clear();
        self.settling.clear();
        self.inward = None;
        if reference_changed {
            self.fast.clear();
            self.fast_speed = None;
        }
    }

    pub(super) fn recent_ff(&self, at: i64) -> bool {
        self.ff_frame.is_some_and(|last| at - last <= 300)
    }

    pub(super) fn recent_transit(&self, at: i64) -> bool {
        self.last_transit.is_some_and(|last| at - last <= 150)
    }

    fn side(&mut self, d: Detection, at: i64, slot: usize, aligned: f64) {
        let stamp = d.stamp;
        let outward = d.raw * sign(slot);
        while self.raw.front().is_some_and(|s| stamp - s.0 > 30) {
            self.raw.pop_front();
        }
        if let Some(&(start, _)) = self.hold.front() {
            if self
                .hold
                .iter()
                .any(|&(s, y)| stamp - s <= 20 && y - outward >= 0.2 - 1e-6)
            {
                self.hold.clear();
                self.raw.clear();
            } else if stamp - start > 30 {
                self.hold.clear();
            } else {
                self.hold.push_back((stamp, outward));
            }
        } else if self
            .raw
            .iter()
            .any(|&(_, peak)| peak - outward >= 0.6 - 1e-6)
            && (d.x < 10. || self.inward.is_none_or(|last| at - last > 30))
        {
            self.hold.push_back((stamp, outward));
            self.jumped = true;
        }
        self.raw.push_back((stamp, outward));
        self.drift.push_back((stamp, aligned * sign(slot)));
        prune(&mut self.drift, stamp, 150, |s| s.0);
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn update(
        &mut self,
        d: Detection,
        at: i64,
        slot: usize,
        aligned: Aligned,
        filtered: f64,
        center: f64,
        reliable: bool,
        inside: bool,
        changing: bool,
        slot_frame: Option<i64>,
        following: bool,
        lead_following: bool,
    ) -> Movement {
        let side = slot != 0 && d.x < 30. && !changing;
        if slot == 0 {
            self.ff_frame = Some(at);
        }
        if !side {
            self.raw.clear();
            self.drift.clear();
            self.hold.clear();
            self.inward = None;
        }
        let mut result = Movement::default();
        let crossed = aligned
            .bounds
            .is_some_and(|(l, r)| aligned.y < r || aligned.y > l);
        let recent_slot = slot_frame.is_some_and(|last| (0..=30).contains(&(at - last)));
        let common = aligned.reference == Reference::Center;
        if d.fresh && self.stamp.is_none_or(|stamp| d.stamp > stamp) {
            self.stamp = Some(d.stamp);
            if side {
                self.side(d, at, slot, aligned.y);
            }
            let sample = Sample {
                stamp: d.stamp,
                raw: d.raw,
                aligned: aligned.y,
                filtered,
                inside,
            };
            let invalid = |last: &Sample| {
                let dt = elapsed(d.stamp, last.stamp);
                (
                    !(0. < dt && dt <= 0.15),
                    (aligned.y - d.raw - (last.aligned - last.raw)).abs() > 0.04 + 3. * dt,
                    (d.raw - last.raw).abs() > 0.04 + 2. * dt,
                )
            };
            if self.fast.back().is_some_and(|last| {
                let (time, geo, _) = invalid(last);
                time || geo
            }) {
                self.fast.clear();
            }
            if self.fast.len() == 8 {
                self.fast.pop_front();
            }
            self.fast.push_back(sample);
            let continuing = self.fast_speed.take().is_some();
            let slow_drift = slot != 0
                && self.jumped
                && !self.recent_ff(at)
                && self
                    .drift
                    .front()
                    .zip(self.drift.back())
                    .is_some_and(|(first, last)| {
                        d.stamp > first.0 && (last.1 - first.1) / elapsed(d.stamp, first.0) <= 0.8
                    });
            let slow_outward = |net: f64| slow_drift && net * sign(slot) > 0.;
            let fast = if reliable && self.fast.len() >= 3 {
                let span = elapsed(d.stamp, self.fast[0].stamp);
                let minimum = if common && !(crossed || recent_slot || continuing) {
                    0.8
                } else {
                    0.4
                };
                let fast = (span >= 0.25)
                    .then(|| {
                        coherent(
                            &self.fast.iter().copied().collect::<Vec<_>>(),
                            |net| net >= minimum && (0.8..=15.).contains(&(net / span)),
                            0.7,
                        )
                    })
                    .flatten();
                fast.filter(|&net| {
                    (crossed
                        || continuing
                        || recent_slot
                        || aligned.bounds.is_some_and(|(l, r)| {
                            ((if net > 0. { l } else { r }) - aligned.y).abs() <= 0.6
                        }))
                        && self.hold.is_empty()
                        && !slow_outward(net)
                })
                .map(|net| (net, net.abs() / span))
            } else {
                None
            };
            if let Some(last) = self.ordinary.back() {
                let (time, geo, raw) = invalid(last);
                if time {
                    self.settling.clear();
                }
                if time || geo || raw {
                    self.ordinary.clear();
                }
            }
            self.ordinary.push_back(sample);
            prune(&mut self.ordinary, d.stamp, 100, |s| s.stamp);
            let ordinary =
                if fast.is_none() && reliable && self.ordinary.len() >= 5 && self.hold.is_empty() {
                    let samples = self
                        .ordinary
                        .iter()
                        .copied()
                        .filter(|s| d.stamp - s.stamp <= 70)
                        .collect::<Vec<_>>();
                    if samples.len() >= 5 && d.stamp - samples[0].stamp >= 60 {
                        let span = elapsed(d.stamp, samples[0].stamp);
                        let min = (if common { 0.35f64 } else { 0.2f64 }).max(0.3 * span);
                        coherent(&samples, |net| net >= min, 0.5).filter(|&net| !slow_outward(net))
                    } else {
                        None
                    }
                } else {
                    None
                };
            if let Some(net) = fast.map(|(net, _)| net).or(ordinary) {
                self.transit = true;
                result.unlock = true;
                if side && net * sign(slot) < 0. {
                    self.inward = Some(at);
                }
            }
            self.fast_speed = fast.map(|(_, speed)| speed);
            self.lane_history.push_back(sample);
            prune(&mut self.lane_history, d.stamp, 200, |s| s.stamp);
            let last_second = self
                .lane_history
                .iter()
                .filter(|s| d.stamp - s.stamp <= 100)
                .collect::<Vec<_>>();
            if following
                && last_second.len() >= 5
                && d.stamp - last_second[0].stamp >= 80
                && (aligned.y - last_second[0].aligned).abs() >= 0.2
            {
                self.transit = true;
            }
            if self.transit {
                self.last_transit = Some(at);
                let old = self.lane_history[0];
                let stalled = d.stamp - old.stamp >= 190 && (aligned.y - old.aligned).abs() < 0.15;
                let near = (aligned.y - center).abs() <= 0.45;
                if stalled || near && self.transit_left {
                    self.transit = false;
                    self.transit_left = false;
                } else {
                    self.transit_left |= !near;
                }
            }
            self.settling.push_back(sample);
            prune(&mut self.settling, d.stamp, 100, |s| s.stamp);
            result.relock = !self.transit
                && !result.unlock
                && (following || lead_following)
                && inside
                && reliable
                && settled(&self.settling.iter().copied().collect::<Vec<_>>(), common);
        }
        if !self.hold.is_empty()
            && aligned.bounds.is_some_and(|(l, r)| {
                if slot == 1 {
                    aligned.y < r
                } else {
                    aligned.y > l
                }
            })
        {
            self.hold.clear();
            self.raw.clear();
        }
        result.hold = !self.hold.is_empty();
        result.speed = d.fresh.then_some(self.fast_speed).flatten();
        result.use_aligned =
            result.speed.is_some() && aligned.bounds.is_some() && (crossed || recent_slot);
        result
    }
}
