//! Display-only alignment and stabilization from ccnc_core's correct.rs.

use std::collections::{BTreeMap, VecDeque};

use super::super::radar::lanes::{interpolate, numpy_interp, valid_curve, Curve};
use super::{CarState, MapState, Model, Number, Slot};

mod departure;
mod motion;
#[cfg(test)]
mod tests;
use departure::Lead;
use motion::Motion;

const SEEN: i64 = 15;
const GEOMETRY_HOLD: i64 = 50;
const CENTER_RATE: f64 = 0.3;
const FOLLOW_RATE: f64 = 1.5;

fn frame(now: u64) -> i64 {
    (now.saturating_add(5_000_000) / 10_000_000) as i64
}

fn elapsed(now: i64, last: i64) -> f64 {
    (now - last) as f64 * 0.01
}

fn median(mut values: Vec<f64>) -> f64 {
    values.sort_by(f64::total_cmp);
    (values[(values.len() - 1) / 2] + values[values.len() / 2]) * 0.5
}

fn cap_step(previous: f64, target: f64, limit: f64) -> f64 {
    previous + (target - previous).clamp(-limit, limit)
}

fn sign(slot: usize) -> f64 {
    if slot == 1 {
        1.
    } else {
        -1.
    }
}

fn active(value: Slot) -> bool {
    value.detect.is_some_and(|n| n.value() != 0.)
}

fn set_lateral(slot: &mut Slot, index: usize, y: f64) {
    slot.lateral = Some(Number::Float(if index == 0 {
        (-y).clamp(-12.8, 12.7)
    } else {
        (y * sign(index)).clamp(0., 5.4)
    }));
}

struct Filter {
    value: f64,
    samples: VecDeque<f64>,
    following_step: bool,
}

impl Filter {
    fn new(value: f64) -> Self {
        Self {
            value,
            samples: VecDeque::from([value; 3]),
            following_step: false,
        }
    }

    fn update(&mut self, target: f64, distance: bool, dt: f64) -> f64 {
        if distance && (target - self.value).abs() > 4. {
            self.samples.clear();
            self.value = target;
            return target;
        }
        let middle = upper_median(&mut self.samples, target);
        let error = middle - self.value;
        self.value = if distance {
            let alpha = 0.3 + (error.abs() - 1.).clamp(0., 3.) * 0.2;
            alpha * middle + (1. - alpha) * self.value
        } else if self.following_step || error.abs() > 0.6 {
            let step = dt * 5.;
            self.following_step = error.abs() > step;
            cap_step(self.value, middle, step)
        } else {
            self.value + 0.3 * error
        };
        self.value
    }
}

fn upper_median(samples: &mut VecDeque<f64>, target: f64) -> f64 {
    if samples.len() == 3 {
        samples.pop_front();
    }
    samples.push_back(target);
    let mut ordered = [0.; 3];
    for (index, &value) in samples.iter().enumerate() {
        ordered[index] = value;
    }
    ordered[..samples.len()].sort_by(f64::total_cmp);
    ordered[samples.len() / 2]
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Reference {
    Map,
    Center,
    Left,
    Right,
}

#[derive(Clone, Copy)]
struct Aligned {
    y: f64,
    reference: Reference,
    bounds: Option<(f64, f64)>,
}

fn road_alignment(map: &MapState, slot: usize, x: f64, y: f64) -> Aligned {
    let cache = &map.lane_cache;
    let indices = [0, 1, 2, 3].map(|i| (i + map.lane_offset) as usize);
    let lines = indices.map(|physical| {
        let lane = cache.lines.get(&physical)?;
        if lane.probability < 0.1 {
            return None;
        }
        let points = cache.geometry.get(&physical)?;
        let near = 0f64.clamp(points.first()?.0, points.last()?.0);
        Some((interpolate(points, x)?, interpolate(points, near)?))
    });
    let left = lines[1];
    let right = lines[2];
    let (shift, reference) = match (left, right) {
        (Some((lh, ln)), Some((rh, rn)))
            if (2.3..=4.8).contains(&(lh - rh)) && (2.3..=4.8).contains(&(ln - rn)) =>
        {
            ((lh - ln + rh - rn) * 0.5, Reference::Center)
        }
        (Some((here, near)), None) => (here - near, Reference::Left),
        (None, Some((here, near))) => (here - near, Reference::Right),
        _ => {
            return Aligned {
                y,
                reference: Reference::Map,
                bounds: None,
            }
        }
    };
    if (1..=2).any(|i| lines[i].is_some() && cache.weak_at(indices[i])) {
        return Aligned {
            y: y - shift,
            reference: Reference::Map,
            bounds: None,
        };
    }
    let (l, r) = [(1, 2), (0, 1), (2, 3)][slot];
    Aligned {
        y: y - shift,
        reference,
        bounds: lines[l]
            .zip(lines[r])
            .map(|(l, r)| (l.0 - shift, r.0 - shift)),
    }
}

fn bend((xs, ys): &Curve, x: f64) -> Option<f64> {
    let len = (1..xs.len())
        .find(|&i| xs[i] <= xs[i - 1])
        .unwrap_or(xs.len());
    if len < 2 || xs.len() != ys.len() || !xs[..len].iter().chain(&ys[..len]).all(|v| v.is_finite())
    {
        return None;
    }
    let x = x.clamp(xs[0], xs[len - 1]);
    let i = xs[..len].partition_point(|&p| p < x).max(1);
    Some(ys[i - 1] + (ys[i] - ys[i - 1]) * (x - xs[i - 1]) / (xs[i] - xs[i - 1]) - ys[0])
}

fn model_alignment(model: &Model, slot: usize, x: f64, y: f64, path: f64) -> Option<f64> {
    let mut bends = model
        .geometry
        .lines
        .iter()
        .skip(1)
        .take(2)
        .filter_map(|line| bend(line, x));
    let lane = bends
        .next()
        .map(|a| bends.next().map_or(a, |b| (a + b) * 0.5));
    let route = (slot == 0 && path > 0. && x <= 80.)
        .then(|| bend(&model.path, x))
        .flatten();
    match (lane, route) {
        (Some(lane), Some(route)) => Some(y + lane + path * (route - lane)),
        (Some(value), None) | (None, Some(value)) => Some(y + value),
        _ => None,
    }
}

#[derive(Default)]
struct EgoFollow {
    model: Option<u64>,
    until: Option<i64>,
    blend: f64,
    path: f64,
    motion: VecDeque<(i64, f64)>,
    confirmed: VecDeque<(i64, f64)>,
    resume: BTreeMap<i64, (f64, i64, f64)>,
    drawn: BTreeMap<i64, (f64, i64, f64)>,
}

impl EgoFollow {
    fn update(
        &mut self,
        now: i64,
        previous: Option<i64>,
        model: Option<&Model>,
        car: CarState,
    ) -> (bool, bool) {
        let was_active = previous.is_some_and(|last| self.until.is_some_and(|until| last <= until));
        if previous.is_some_and(|last| !(0..=SEEN).contains(&(now - last))) {
            self.until = None;
            self.motion.clear();
            self.confirmed.clear();
        }
        if let Some(model) = model.filter(|m| Some(m.stamp) != self.model) {
            self.model = Some(model.stamp);
            let mut velocities = [1, 2].into_iter().filter_map(|i| {
                let p = *model.geometry.probs.get(i)?;
                let line = model.geometry.lines.get(i)?;
                if !p.is_finite()
                    || p < 0.1
                    || !valid_curve(line)
                    || line.0[0] > 0.
                    || *line.0.last()? < 5.
                {
                    return None;
                }
                let [y0, ym, y5] = [0., 2.5, 5.].map(|x| numpy_interp(line, x));
                Some(car.speed * (-3. * y0 + 4. * ym - y5) / 5.)
            });
            if let Some(a) = velocities.next() {
                match velocities.next() {
                    None => self.confirmed.push_back((now, a)),
                    Some(b) if (a - b).abs() <= 0.5 => {
                        self.confirmed.push_back((now, (a + b) * 0.5));
                        self.motion.push_back((now, (a + b) * 0.5));
                    }
                    _ => {}
                }
            }
        }
        let [left, right] = car.blinkers;
        let moving = |samples: &mut VecDeque<(i64, f64)>| {
            while samples.front().is_some_and(|s| now - s.0 > 30) {
                samples.pop_front();
            }
            left != right
                && samples.len() >= 4
                && samples.back().unwrap().0 - samples.front().unwrap().0 >= 15
                && median(samples.iter().map(|s| s.1).collect()) * if left { 1. } else { -1. }
                    >= 0.3
        };
        let motion = moving(&mut self.motion);
        let confirmed = moving(&mut self.confirmed);
        let auto = model.is_some_and(|m| m.lane_change_direction.is_some() || m.lane_change_active);
        if auto || motion {
            self.until = Some(now + 100);
        }
        let active = self.until.is_some_and(|until| now <= until);
        if was_active && !active {
            self.resume = std::mem::take(&mut self.drawn);
        } else if !was_active && active {
            self.resume.clear();
        }
        self.resume
            .retain(|_, (_, last, _)| (0..=SEEN).contains(&(now - *last)));
        let dt = previous.map_or(0., |last| elapsed(now, last).clamp(0., 0.25));
        self.blend = (self.blend + (if active { 1. } else { -1. }) * dt / 0.5).clamp(0., 1.);
        let uncertain = model
            .and_then(|m| m.geometry.probs.get(1..3))
            .is_some_and(|p| p[0].max(p[1]) < 0.5);
        self.path = if self.blend > 0. {
            (self.path + (if uncertain { 1. } else { -1. }) * dt / 0.5).clamp(0., 1.)
        } else {
            0.
        };
        let change_active =
            (left || right || model.is_some_and(|m| m.lane_change_direction.is_some()))
                && (auto || confirmed);
        (active, change_active)
    }
}

#[derive(Clone, Copy)]
struct Detection {
    key: i64,
    born: f64,
    stamp: i64,
    x: f64,
    raw: f64,
    fresh: bool,
}

struct Track {
    born: f64,
    frame: i64,
    slot: usize,
    reference: Reference,
    valid_frame: Option<i64>,
    slot_frame: Option<i64>,
    boundary_follow: bool,
    locked: bool,
    following: bool,
    output: f64,
    aligned: f64,
    bounds: Option<(f64, f64)>,
    distance: Filter,
    lateral: Filter,
    motion: Motion,
    lead: Lead,
    previous_aligned: Option<(usize, f64, i64)>,
    handover: Option<(f64, i64)>,
}

impl Track {
    fn new(
        detection: Detection,
        slot: usize,
        at: i64,
        aligned: Aligned,
        inside: bool,
        reliable: bool,
    ) -> Self {
        let lock = inside && reliable;
        Self {
            born: detection.born,
            frame: at,
            slot,
            reference: aligned.reference,
            valid_frame: None,
            slot_frame: None,
            boundary_follow: !inside,
            locked: lock,
            following: !lock,
            output: aligned.y,
            aligned: aligned.y,
            bounds: aligned.bounds,
            distance: Filter::new(detection.x),
            lateral: Filter::new(aligned.y),
            motion: Motion::default(),
            lead: Lead::default(),
            previous_aligned: None,
            handover: None,
        }
    }

    fn valid_at(&self, now: i64) -> bool {
        self.valid_frame
            .is_some_and(|at| (0..=GEOMETRY_HOLD).contains(&(now - at)))
    }
}

#[derive(Clone, Copy)]
struct SlotHistory {
    born: f64,
    frame: i64,
    slot: usize,
    pending: Option<(usize, i64, i64, u8)>,
}

pub(super) struct PositionCorrection {
    frame: Option<i64>,
    centers: [f64; 2],
    tracks: BTreeMap<i64, Track>,
    slots: BTreeMap<i64, SlotHistory>,
    displayed: [Option<i64>; 3],
    previous: [Option<Drawn>; 3],
    ego: EgoFollow,
}

impl Default for PositionCorrection {
    fn default() -> Self {
        Self {
            frame: None,
            centers: [3., -3.],
            tracks: BTreeMap::new(),
            slots: BTreeMap::new(),
            displayed: [None; 3],
            previous: [None; 3],
            ego: EgoFollow::default(),
        }
    }
}

#[derive(Clone, Copy)]
struct Drawn {
    key: i64,
    at: i64,
    x: f64,
    rate: f64,
    aligned: f64,
    output: f64,
    stable: bool,
    reference: Reference,
}

impl PositionCorrection {
    pub(super) fn draw(
        &mut self,
        map: &MapState,
        model: Option<&Model>,
        radar_stamp: Option<u64>,
        now: u64,
        car: CarState,
        holding: bool,
        slots: &mut [Slot; 5],
    ) {
        let at = frame(now);
        let previous = self.frame.replace(at);
        let dt = previous.map_or(0., |last| elapsed(at, last).clamp(0., 0.15));
        let (ego_active, change_active) = self.ego.update(at, previous, model, car);
        let changing = car.blinker
            || model.is_some_and(|model| model.lane_change_direction.is_some())
            || map.lane_offset != 0;
        let centers = [0, 1].map(|side| model.and_then(|m| m.geometry.side_center(side, 0.1)));
        for (side, center) in centers.into_iter().enumerate() {
            if let Some(center) = center {
                let target = self.centers[side]
                    + (center * sign(side + 1) - self.centers[side]) * -(-dt).exp_m1();
                self.centers[side] = cap_step(self.centers[side], target, dt * CENTER_RATE);
            }
        }
        self.tracks
            .retain(|key, t| map.objects.get(key).is_some_and(|o| o.born == t.born));
        let detections = std::array::from_fn::<_, 3, _>(|slot| {
            if !active(slots[slot]) {
                return None;
            }
            let key = map.selected[slot]?;
            let object = map.objects.get(&key)?;
            let &(x, raw) = map.local.get(&key)?;
            Some(Detection {
                key,
                born: object.born,
                stamp: (object.seen * 100.).round_ties_even() as i64,
                x,
                raw,
                fresh: radar_stamp.is_some_and(|stamp| super::seconds(stamp) == object.seen),
            })
        });
        let mut ego_targets = [None; 3];
        for (slot, detection) in detections.into_iter().enumerate() {
            let Some(d) = detection else { continue };
            if map.remembered[slot] {
                // The selector still owns this object. Keep its last drawing,
                // even after the short window for reusing a measured filter.
                set_lateral(
                    &mut slots[slot],
                    slot,
                    self.tracks.get(&d.key).map_or(d.raw, |t| t.output),
                );
                continue;
            }
            let mut aligned = road_alignment(map, slot, d.x, d.raw);
            if self.ego.blend > 0. {
                if let Some(target) =
                    model.and_then(|m| model_alignment(m, slot, d.x, d.raw, self.ego.path))
                {
                    aligned.y += self.ego.blend * (target - aligned.y);
                }
            }
            let common = aligned.reference == Reference::Center;
            let center = match aligned.bounds {
                Some((left, right)) if common && left > right => (left + right) * 0.5,
                _ if slot == 0 => 0.,
                _ => self.centers[slot - 1],
            };
            let clearance = aligned.bounds.map_or(f64::NEG_INFINITY, |(l, r)| {
                (l - aligned.y)
                    .min(aligned.y - r)
                    .min(l - center)
                    .min(center - r)
            });
            let reliable = aligned.bounds.is_some() && (slot == 0 || centers[slot - 1].is_some());
            let margin = if common { 0.15 } else { 0.35 };
            let inside = clearance >= margin;
            let new_track = || Track::new(d, slot, at, aligned, inside, reliable);
            let t = self.tracks.entry(d.key).or_insert_with(new_track);
            if !(0..=SEEN).contains(&(at - t.frame)) {
                *t = new_track();
            }
            if self.ego.blend > 0. {
                if let Some((old_slot, old_y, last)) = t.previous_aligned {
                    if old_slot != slot && (0..=SEEN).contains(&(at - last)) {
                        t.handover = Some((old_y - aligned.y, at));
                    }
                }
                if let Some((offset, start)) = t.handover {
                    let left = 1. - elapsed(at, start) / 0.3;
                    if left > 0. {
                        aligned.y += offset * left;
                    } else {
                        t.handover = None;
                    }
                }
                t.previous_aligned = Some((slot, aligned.y, at));
            } else {
                t.previous_aligned = None;
                t.handover = None;
            }
            let dt = elapsed(at, t.frame).clamp(0., 0.15);
            let x = t.distance.update(d.x, true, dt);
            let mut filtered = t.lateral.update(aligned.y, false, dt);
            if let Some((born, _, output)) = self.ego.resume.remove(&d.key) {
                if born == d.born {
                    filtered = output;
                    t.output = output;
                    t.lateral = Filter::new(output);
                }
            }
            t.aligned = aligned.y;
            t.bounds = aligned.bounds;
            let clearance = aligned.bounds.map_or(f64::NEG_INFINITY, |(l, r)| {
                (l - aligned.y)
                    .min(aligned.y - r)
                    .min(l - center)
                    .min(center - r)
            });
            let center_valid = aligned
                .bounds
                .is_some_and(|(l, r)| l > r && (r..=l).contains(&center));
            if center_valid && clearance < margin {
                t.boundary_follow = true;
            } else if clearance >= if common { 0.35 } else { 0.55 } {
                t.boundary_follow = false;
            }
            let inside = clearance >= margin && !t.boundary_follow;
            let transfer = t.slot != slot && t.reference == aligned.reference;
            if t.slot != slot || t.reference != aligned.reference {
                t.slot_frame = transfer.then_some(at);
                t.motion.change_reference(t.reference != aligned.reference);
                t.valid_frame = None;
                t.locked &= t.slot == slot;
            }
            let (exit_follow, carried_output) = t.lead.exit_follow(
                t.slot,
                slot,
                changing || t.reference != aligned.reference,
                at,
            );
            if let Some(output) = carried_output {
                t.output = output;
            }
            t.slot = slot;
            t.reference = aligned.reference;
            if inside && reliable && d.fresh {
                t.valid_frame = Some(at);
            }
            let geometry_hold = t.locked && !center_valid && t.valid_at(at);
            t.following =
                !t.locked || (!inside && !geometry_hold) || (!reliable && !t.valid_at(at));
            let movement = t.motion.update(
                d,
                at,
                slot,
                aligned,
                filtered,
                center,
                center_valid && reliable,
                inside,
                changing,
                t.slot_frame,
                t.following,
                t.lead.following(),
            );
            if movement.unlock {
                t.locked = false;
                t.following = true;
            } else if movement.relock {
                t.locked = true;
                t.following = false;
            }
            if slot == 0 && !changing {
                t.lead.update(
                    d,
                    at,
                    model,
                    &t.motion,
                    aligned.y,
                    aligned.bounds,
                    inside && center_valid && reliable && t.locked && !t.following,
                    t.following,
                    movement.relock,
                    t.output,
                );
            }
            if exit_follow {
                t.locked = false;
                t.following = true;
            }
            let target = if !t.following {
                center
            } else if movement.use_aligned {
                aligned.y
            } else {
                filtered
            };
            let rate = if !t.following {
                CENTER_RATE
            } else {
                movement
                    .speed
                    .map_or(FOLLOW_RATE, |speed| {
                        (1.4 * speed + 1.).clamp(FOLLOW_RATE, 15.)
                    })
                    .max(if exit_follow { 3. } else { FOLLOW_RATE })
            };
            let prevent_pull = !t.following
                && t.motion.recent_transit(at)
                && (center - t.output) * (aligned.y - t.output) < 0.
                && (aligned.y - t.output).abs() > 0.15;
            if !movement.hold && !prevent_pull {
                t.output = cap_step(t.output, target, rate * dt);
            }
            if !movement.hold {
                t.lead.draw(
                    at,
                    center,
                    if movement.use_aligned {
                        aligned.y
                    } else {
                        filtered
                    },
                    rate,
                    dt,
                    d.fresh,
                );
            }
            t.frame = at;
            slots[slot].distance = Some(Number::Float((x * 0.8).clamp(0., 204.7)));
            set_lateral(&mut slots[slot], slot, t.lead.drawing().unwrap_or(t.output));
            ego_targets[slot] = (ego_active && aligned.reference != Reference::Map)
                .then_some(filtered.clamp(aligned.y - 0.25, aligned.y + 0.25));
        }
        let selected = detections.map(|d| d.map(|d| d.key));
        self.stabilize(selected, detections, at, holding, change_active, slots);
        if ego_active {
            self.previous = [None; 3];
            for (slot, key) in self.displayed.into_iter().enumerate() {
                if let Some((d, output)) = detections
                    .into_iter()
                    .zip(ego_targets)
                    .find_map(|(d, target)| d.filter(|d| Some(d.key) == key).zip(target))
                    .filter(|_| active(slots[slot]))
                {
                    set_lateral(&mut slots[slot], slot, output);
                    let y = slots[slot].lateral.unwrap().value() * sign(slot);
                    self.ego.drawn.insert(d.key, (d.born, at, y));
                }
            }
        } else {
            self.inherit(detections, at, changing, slots);
        }
    }

    fn stabilize(
        &mut self,
        selected: [Option<i64>; 3],
        detections: [Option<Detection>; 3],
        at: i64,
        holding: bool,
        change_active: bool,
        slots: &mut [Slot; 5],
    ) {
        let previous = std::mem::replace(&mut self.displayed, selected);
        let originals = *slots;
        if holding {
            self.slots.clear();
            if selected[0].is_none() {
                for slot in [1, 2] {
                    if let Some(key) = selected[slot].filter(|key| Some(*key) == previous[0]) {
                        if let Some(track) =
                            self.tracks.get(&key).filter(|t| t.output * sign(slot) < 0.)
                        {
                            move_slot(slots, originals, slot, 0, track.output);
                            self.displayed[0] = Some(key);
                            self.displayed[slot] = None;
                            break;
                        }
                    }
                }
            }
            return;
        }
        self.slots.retain(|key, s| {
            selected.contains(&Some(*key)) && (0..=SEEN).contains(&(at - s.frame))
        });
        for (slot, detection) in detections.into_iter().enumerate() {
            let Some(d) = detection else { continue };
            let history = self.slots.entry(d.key).or_insert(SlotHistory {
                born: d.born,
                frame: at,
                slot,
                pending: None,
            });
            if history.born != d.born {
                *history = SlotHistory {
                    born: d.born,
                    frame: at,
                    slot,
                    pending: None,
                };
            }
            let old = history.slot;
            let track = self.tracks.get(&d.key);
            let common_y = track.map_or(d.raw, |t| {
                if slot == 0 {
                    t.output
                } else {
                    t.output.clamp(-5.4, 5.4)
                }
            });
            let aligned_y = track.map_or(common_y, |t| t.aligned);
            let representable =
                old == 0 || common_y * sign(old) >= 0. && aligned_y * sign(old) >= 0.;
            let interior = track.is_some_and(|t| {
                t.bounds
                    .is_some_and(|(l, r)| (l - t.aligned).min(t.aligned - r) >= 0.35)
            });
            let immediate = slot == 0
                && old != 0
                && change_active
                && previous[0].is_none()
                && history.pending.is_none_or(|p| p.0 != slot)
                && interior;
            if old == slot || selected[old].is_some() || !representable || immediate {
                history.slot = slot;
                history.pending = None;
            } else {
                let pending = history.pending.get_or_insert((slot, d.stamp, d.stamp, 1));
                if pending.0 != slot {
                    *pending = (slot, d.stamp, d.stamp, 1);
                } else if pending.2 != d.stamp {
                    pending.2 = d.stamp;
                    pending.3 = pending.3.saturating_add(1);
                }
                if (slot == 0 || common_y * sign(slot) >= 0.)
                    && d.stamp - pending.1 >= 20
                    && pending.3 >= 3
                {
                    history.slot = slot;
                    history.pending = None;
                }
            }
            history.frame = at;
            if history.slot != slot {
                move_slot(slots, originals, slot, history.slot, common_y);
                self.displayed[slot] = None;
                self.displayed[history.slot] = Some(d.key);
            }
        }
    }

    fn inherit(
        &mut self,
        detections: [Option<Detection>; 3],
        at: i64,
        changing: bool,
        slots: &mut [Slot; 5],
    ) {
        let previous = std::mem::take(&mut self.previous);
        if changing {
            return;
        }
        for (slot, key) in self.displayed.into_iter().enumerate() {
            let Some((d, t)) = detections
                .into_iter()
                .flatten()
                .find(|d| Some(d.key) == key)
                .and_then(|d| self.tracks.get_mut(&d.key).map(|t| (d, t)))
                .filter(|(_, t)| t.frame == at && active(slots[slot]))
            else {
                continue;
            };
            let stable = t.locked
                && !t.following
                && !t.boundary_follow
                && t.valid_at(at)
                && if slot == 0 {
                    t.reference != Reference::Map
                } else {
                    t.slot == slot && t.reference == Reference::Center && !t.motion.recent_ff(at)
                };
            let mut rate = 0.;
            if let Some(old) = previous[slot].filter(|old| (1..=SEEN).contains(&(at - old.at))) {
                let dt = elapsed(at, old.at);
                if old.key == d.key {
                    rate = (d.x - old.x) / dt;
                } else if stable && old.stable {
                    let inherit = if slot == 0 {
                        old.reference == t.reference
                            && t.aligned.abs() <= 1.2
                            && old.output.abs() <= 0.4
                    } else {
                        d.x < 30.
                            && (d.x - old.x).abs() <= 3.
                            && (d.x - old.x - old.rate * dt).abs() <= 3.
                            && (t.aligned - old.aligned).abs() <= 0.35
                            && t.bounds.is_some_and(|(l, r)| {
                                [t.aligned, old.aligned, old.output].into_iter().all(|y| {
                                    r + 0.35 <= y
                                        && y <= l - 0.35
                                        && (y - self.centers[slot - 1]).abs() <= 0.6
                                })
                            })
                    };
                    if inherit {
                        t.output = old.output;
                        t.lead.inherit(old.output);
                        set_lateral(&mut slots[slot], slot, t.output);
                    }
                }
            }
            self.previous[slot] = Some(Drawn {
                key: d.key,
                at,
                x: d.x,
                rate,
                aligned: t.aligned,
                output: slots[slot].lateral.unwrap().value() * sign(slot),
                stable,
                reference: t.reference,
            });
        }
    }
}

fn move_slot(slots: &mut [Slot; 5], originals: [Slot; 5], from: usize, to: usize, y: f64) {
    slots[from].detect = Some(Number::Integer(0));
    slots[to] = originals[from];
    set_lateral(&mut slots[to], to, y);
}
