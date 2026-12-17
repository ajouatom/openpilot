//! A lead's departure needs coherent radar motion and a separate model report.

use super::{cap_step, median, motion::Motion, Detection, Model, CENTER_RATE, FOLLOW_RATE};
use std::collections::VecDeque;

#[derive(Clone, Copy)]
struct Vision {
    stamp: u64,
    frame: i64,
    x: f64,
    y: f64,
    matched: bool,
}

struct Trail {
    sign: f64,
    start: i64,
    count: u8,
    peak: f64,
    progress: i64,
    distance: f64,
}

#[derive(Default)]
struct Departure {
    baseline: f64,
    raw_baseline: f64,
    vision_baseline: Option<f64>,
    paired: VecDeque<(i64, f64)>,
    stamp: Option<i64>,
    trail: Option<Trail>,
    radar_ready: Option<i64>,
    rejected: bool,
    released_at: Option<i64>,
    following: bool,
    output: f64,
}

impl Departure {
    fn radar_baseline(&mut self, motion: &Motion, stamp: i64) {
        let recent = || motion.settling.iter().filter(|s| stamp - s.stamp <= 100);
        self.baseline = median(recent().map(|s| s.aligned).collect());
        self.raw_baseline = median(recent().map(|s| s.raw).collect());
    }

    fn vision_baseline(&mut self) {
        self.vision_baseline =
            (!self.paired.is_empty()).then(|| median(self.paired.iter().map(|s| s.1).collect()));
    }

    fn update_trail(&mut self, d: Detection, at: i64, aligned: f64, (left, right): (f64, f64)) {
        let dev = aligned - self.baseline;
        if dev.abs() < 0.25 {
            self.radar_ready = None;
            self.rejected = false;
        }
        if dev.abs() < 0.5 {
            self.trail = None;
            self.stamp = Some(d.stamp);
            return;
        }
        let sign = if dev >= 0. { 1. } else { -1. };
        let distance = sign * ((if sign > 0. { left } else { right }) - aligned);
        if self.trail.as_ref().is_some_and(|t| {
            t.sign != sign
                || self.stamp.is_some_and(|s| d.stamp - s > 15)
                || t.peak - dev.abs() > 0.1
        }) {
            self.trail = None;
        }
        let trail = self.trail.get_or_insert(Trail {
            sign,
            start: d.stamp,
            count: 0,
            peak: dev.abs(),
            progress: d.stamp,
            distance,
        });
        if dev.abs() > trail.peak + 1e-6 {
            trail.peak = dev.abs();
            trail.progress = d.stamp;
        }
        trail.count = trail.count.saturating_add(1);
        if d.stamp - trail.progress > 25 {
            self.trail = None;
        } else if d.stamp - trail.start >= 30
            && trail.count >= 3
            && distance < trail.distance
            && sign * (d.raw - self.raw_baseline) >= 0.35
            && self.radar_ready.is_none()
            && !self.rejected
        {
            self.radar_ready = Some(at);
            self.rejected = self.vision_baseline.is_none();
        }
        self.stamp = Some(d.stamp);
    }
}

#[derive(Default)]
pub(super) struct Lead {
    vision: VecDeque<Vision>,
    departure: Option<Departure>,
    exit_until: Option<i64>,
    updated: Option<i64>,
}

impl Lead {
    pub(super) fn exit_follow(
        &mut self,
        old: usize,
        slot: usize,
        changing: bool,
        at: i64,
    ) -> (bool, Option<f64>) {
        let mut output = None;
        if changing || slot == 0 {
            self.exit_until = None;
        } else if old == 0 {
            if let Some(d) = self.departure.as_ref().filter(|d| {
                d.following
                    && d.released_at
                        .is_some_and(|last| (0..=200).contains(&(at - last)))
            }) {
                self.exit_until = Some(at + 100);
                output = Some(d.output);
            }
        }
        if changing || old != slot || slot != 0 {
            self.departure = None;
            self.vision.clear();
            self.updated = None;
        }
        (
            slot != 0 && self.exit_until.is_some_and(|until| at <= until),
            output,
        )
    }

    pub(super) fn following(&self) -> bool {
        self.departure.as_ref().is_some_and(|d| d.following)
    }

    pub(super) fn drawing(&self) -> Option<f64> {
        self.departure
            .as_ref()
            .filter(|d| d.released_at.is_some())
            .map(|d| d.output)
    }

    pub(super) fn inherit(&mut self, y: f64) {
        if let Some(d) = self.departure.as_mut() {
            d.output = y;
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn update(
        &mut self,
        d: Detection,
        at: i64,
        model: Option<&Model>,
        motion: &Motion,
        aligned: f64,
        bounds: Option<(f64, f64)>,
        eligible: bool,
        following: bool,
        relock: bool,
        output: f64,
    ) {
        let vision = model.and_then(|m| {
            m.first_lead.map(|(x, y)| Vision {
                stamp: m.stamp,
                frame: at,
                x,
                y,
                matched: (x - d.x).abs() <= 3f64.max(0.2 * d.x),
            })
        });
        if let Some(report) =
            vision.filter(|v| self.vision.back().is_none_or(|last| last.stamp != v.stamp))
        {
            self.vision.push_back(report);
        }
        self.vision.retain(|v| at - v.frame <= 100);
        if d.fresh && self.updated.is_none_or(|last| d.stamp > last) {
            self.updated = Some(d.stamp);
            if following
                && self
                    .departure
                    .as_ref()
                    .is_some_and(|d| d.released_at.is_none())
            {
                self.departure = None;
            }
            if let Some(dep) = self.departure.as_mut() {
                if following && dep.released_at.is_some() {
                    dep.following = true;
                }
            }
            if let Some(bounds) = bounds.filter(|_| eligible && !motion.settling.is_empty()) {
                let mut init = false;
                let dep = self.departure.get_or_insert_with(|| {
                    init = true;
                    Departure {
                        output,
                        ..Departure::default()
                    }
                });
                if init || relock && dep.released_at.is_some() {
                    dep.following = false;
                    dep.radar_baseline(motion, d.stamp);
                    dep.paired = self
                        .vision
                        .iter()
                        .filter(|v| v.matched)
                        .map(|v| (v.frame, v.y))
                        .collect();
                    dep.vision_baseline();
                    dep.trail = None;
                    dep.radar_ready = None;
                    dep.rejected = false;
                }
                if !dep.following {
                    if (aligned - dep.baseline).abs() <= 0.25 {
                        dep.radar_baseline(motion, d.stamp);
                        dep.paired.retain(|&(frame, _)| at - frame <= 100);
                        if let Some(v) = vision.filter(|v| v.matched) {
                            dep.paired.push_back((at, v.y));
                        }
                        dep.vision_baseline();
                    }
                    dep.update_trail(d, at, aligned, bounds);
                }
            } else if let Some(dep) = self.departure.as_mut() {
                dep.trail = None;
            }
        }
        let Some(dep) = self
            .departure
            .as_mut()
            .filter(|d| !d.following && !d.rejected)
        else {
            return;
        };
        let Some(ready) = dep.radar_ready else { return };
        let dev = aligned - dep.baseline;
        let sign = if dev >= 0. { 1. } else { -1. };
        let still_moving = dep.trail.as_ref().is_some_and(|t| {
            dev.abs() >= 0.5
                && sign == t.sign
                && t.peak - dev.abs() <= 0.1
                && d.stamp - t.progress <= 25
                && sign * (d.raw - dep.raw_baseline) >= 0.35
        });
        let moved = dep.vision_baseline.is_some_and(|baseline| {
            self.vision.iter().any(|v| {
                ready - v.frame <= 50
                    && at - v.frame <= 50
                    && v.matched
                    && sign * (v.y - baseline) >= 0.3
            })
        });
        let farther = vision.is_some_and(|v| !v.matched && v.x > d.x + 5.);
        if at - ready <= 50 && still_moving && (moved || farther) {
            if dep.released_at.is_none() {
                dep.output = output;
            }
            dep.released_at = Some(at);
            dep.following = true;
        } else if at - ready >= 50 {
            dep.rejected = true;
        }
    }

    pub(super) fn draw(
        &mut self,
        at: i64,
        center: f64,
        target: f64,
        rate: f64,
        dt: f64,
        fresh: bool,
    ) {
        if let Some(d) = self.departure.as_mut().filter(|d| d.released_at.is_some()) {
            let (target, rate) = if d.following {
                let rate = if fresh {
                    rate.max(if d.released_at.is_some_and(|last| at - last <= 50) {
                        3.
                    } else {
                        FOLLOW_RATE
                    })
                } else {
                    FOLLOW_RATE
                };
                (target, rate)
            } else {
                (center, CENTER_RATE)
            };
            d.output = cap_step(d.output, target, rate * dt);
        }
    }
}
