//! In-card position display on the local radar selector.

use crate::{
    pos::{display_a::DisplayA, display_b::DisplayB, Common, FrameIn, Obj, Vid},
    radar::{lanes::Lanes, select::approach_only, MapState},
};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum PositionMode {
    #[default]
    Precise,
    A,
    B,
}

impl From<i32> for PositionMode {
    fn from(value: i32) -> Self {
        match value {
            1 => Self::A,
            2 => Self::B,
            _ => Self::Precise,
        }
    }
}

#[derive(Clone, Copy, Default)]
pub struct Motion {
    pub yaw: Option<f64>,
    pub lead: Option<(f64, f64)>,
}

enum Drawing {
    A(DisplayA),
    B(DisplayB),
}

pub(super) struct Position {
    common: Common,
    drawing: Drawing,
}

impl Position {
    pub(super) fn draw(
        state: &mut Option<Self>,
        mode: PositionMode,
        map: &MapState,
        usable: bool,
        motion: Motion,
    ) -> ([Option<Vid>; 3], [Option<f64>; 3]) {
        let Some(now) = map.now else {
            return ([None; 3], [None; 3]);
        };
        let current_mode = state.as_ref().map(|s| match &s.drawing {
            Drawing::A(_) => PositionMode::A,
            Drawing::B(_) => PositionMode::B,
        });
        if current_mode != Some(mode) {
            let drawing = match mode {
                PositionMode::A => Drawing::A(DisplayA::default()),
                PositionMode::B => Drawing::B(DisplayB::default()),
                PositionMode::Precise => unreachable!("precise display uses position correction"),
            };
            *state = Some(Self {
                common: Common::default(),
                drawing,
            });
        }
        let state = state.as_mut().unwrap();
        let selected = if usable { map.selected } else { [None; 3] };
        let mut keys = Vec::new();
        if usable {
            keys.extend(selected.into_iter().flatten());
            keys.extend(state.common.tracks.keys().copied());
            keys.extend(state.common.slots.iter().filter_map(|slot| slot.owner));
            keys.sort_unstable();
            keys.dedup();
        }
        let offset = map.lane_offset;
        let lanes = map.lane_cache.view(offset, false, (0., 0.), false);
        let objs = keys
            .into_iter()
            .filter_map(|vid| {
                let object = map.objects.get(&vid)?;
                let &(x, y) = map.local.get(&vid)?;
                Some(Obj {
                    vid,
                    x,
                    y,
                    seen: object.seen,
                    report: object.report,
                    lines: std::array::from_fn(|i| lanes.boundary(i as i64 + offset, x)),
                    side_ok: object.last_motion.0 >= -1. / 3.6
                        && !approach_only(object)
                        && !map.bridge.is_some_and(|bridge| bridge.key == vid),
                })
            })
            .collect();
        let frame = FrameIn {
            now,
            yaw: motion.yaw,
            selected,
            lead: motion.lead,
            objs,
            heading: road_heading(&lanes, offset),
        };
        let out = state.common.update(&frame);
        let drawn = match &mut state.drawing {
            Drawing::A(display) => display.draw(&state.common, &out, &frame),
            Drawing::B(display) => display.draw(&state.common, &out, now),
        };
        (out.assigned, drawn)
    }
}

/// The road's heading in the ego frame (left +): the slope at x = 0 of a quadratic fit to the midline of ego's
/// inner lines at 0-30 m, where the lane is 1.8-5.5 m wide; None with fewer than four such points.
fn road_heading(lanes: &Lanes<'_>, offset: i64) -> Option<f64> {
    let mut s = [0f64; 5];
    let mut t = [0f64; 3];
    let mut n = 0;
    for x in [0., 5., 10., 15., 20., 30.] {
        let (Some(a), Some(b)) = (lanes.boundary(offset + 1, x), lanes.boundary(offset + 2, x))
        else {
            continue;
        };
        if !(1.8..=5.5).contains(&(a - b)) {
            continue;
        }
        let y = 0.5 * (a + b);
        let mut xp = 1.;
        for k in 0..5 {
            s[k] += xp;
            if k < 3 {
                t[k] += xp * y;
            }
            xp *= x;
        }
        n += 1;
    }
    if n < 4 {
        return None;
    }
    let m = [[s[0], s[1], s[2]], [s[1], s[2], s[3]], [s[2], s[3], s[4]]];
    let det = |m: [[f64; 3]; 3]| {
        m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
            - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
            + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
    };
    let d = det(m);
    if d.abs() < 1e-9 {
        return None;
    }
    let mut q = m;
    for r in 0..3 {
        q[r][1] = t[r];
    }
    Some((det(q) / d).atan())
}
