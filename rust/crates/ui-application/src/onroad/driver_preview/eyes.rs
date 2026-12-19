//! Pearl-eye DM character: `selfdrive/ui/dm_preview.py` and the state kept
//! by `selfdrive/ui/onroad/driver_preview.py` in joongyu01/carrot-wip-dev
//! (in carrot-wip since "ui: replace DM camera inset with pearl animated
//! eyes"). Display only: nothing here feeds monitoring policy.
use super::policy;
use crate::paint::color;

pub const MAX_AGE: f64 = 0.5;
pub const PEARL: u32 = color(244, 237, 223, 255);
pub const PUPIL: u32 = color(58, 53, 48, 255);
pub const SHADOW: u32 = color(15, 17, 22, 210);
pub const UNKNOWN: u32 = color(145, 145, 153, 220);
pub const WARNING: u32 = color(255, 151, 105, 255);
pub const HANDS: u32 = color(160, 204, 229, 255);

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Expression {
    pub x: f64,
    pub y: f64,
    pub left_open: f64,
    pub right_open: f64,
    pub left_known: bool,
    pub right_known: bool,
}

/// One side of driverStateV2 (leftDriverData or rightDriverData).
#[derive(Clone, Copy, Debug)]
pub struct Driver<'a> {
    pub orientation: &'a [f64],
    pub orientation_std: &'a [f64],
    pub left_eye: f64,
    pub right_eye: f64,
    pub left_blink: f64,
    pub right_blink: f64,
    pub sunglasses: f64,
}

/// Mirrors head pose into cartoon pupils; this is not measured ocular gaze.
/// Eye confidence and sunglasses gate blink display only. Unknown eyes have
/// no pupil and are distinct from a measured closed eyelid.
pub fn expression(driver: &Driver<'_>) -> Expression {
    let (pose, deviation) = (driver.orientation, driver.orientation_std);
    let pose_known = pose.len() == 3
        && deviation.len() == 3
        && pose.iter().chain(deviation).all(|value| value.is_finite())
        && deviation[..2]
            .iter()
            .all(|value| (0.0..0.3).contains(value));
    let (x, y) = if pose_known {
        (
            (-pose[1] / 0.6).clamp(-1.0, 1.0),
            (pose[0] / 0.5).clamp(-1.0, 1.0),
        )
    } else {
        (0.0, 0.0)
    };
    // Range checks are false for NaN, like the source's isfinite tests.
    let eyelid = |confidence: f64, blink: f64| {
        let known = (0.0..0.9).contains(&driver.sunglasses)
            && confidence > 0.65
            && confidence <= 1.0
            && (0.0..=1.0).contains(&blink);
        if known {
            ((1.0 - blink).max(0.08), true)
        } else {
            (1.0, false)
        }
    };
    let (left_open, left_known) = eyelid(driver.left_eye, driver.left_blink);
    let (right_open, right_known) = eyelid(driver.right_eye, driver.right_blink);
    Expression {
        x,
        y,
        left_open,
        right_open,
        left_known,
        right_known,
    }
}

pub fn smooth(previous: Option<Expression>, target: Expression, dt: f64) -> Expression {
    let Some(previous) = previous else {
        return target;
    };
    let dt = dt.clamp(0.0, 0.1);
    let alpha = 1.0 - (-dt / 0.08).exp();
    let eyelid = |old: f64, new: f64, was_known: bool, known: bool| {
        if !known || !was_known {
            return new;
        }
        // Closing follows a brief model blink quickly; opening softens over ~60 ms.
        let weight = 1.0 - (-dt / if new < old { 0.018 } else { 0.06 }).exp();
        old + weight * (new - old)
    };
    Expression {
        x: previous.x + alpha * (target.x - previous.x),
        y: previous.y + alpha * (target.y - previous.y),
        left_open: eyelid(
            previous.left_open,
            target.left_open,
            previous.left_known,
            target.left_known,
        ),
        right_open: eyelid(
            previous.right_open,
            target.right_open,
            previous.right_known,
            target.right_known,
        ),
        left_known: target.left_known,
        right_known: target.right_known,
    }
}

/// What one draw of the preview reads from the messages.
#[derive(Clone, Copy, Debug)]
pub struct Sample<'a> {
    pub now: f64,
    pub monitoring_fresh: bool,
    /// The driverStateV2 publication is fresh; `update` also wants its
    /// frameId to advance.
    pub driver_fresh: bool,
    pub frame_id: u32,
    pub camera_unavailable: bool,
    pub face_detected: bool,
    pub distracted: bool,
    pub lockout: bool,
    pub wheel_policy: bool,
    pub rhd: bool,
    pub driver: Driver<'a>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Frame {
    pub kind: &'static str,
    pub label: &'static str,
    pub expression: Option<Expression>,
}

/// State between draws; `Eyes::default()` is the source's
/// `_reset_expression`.
#[derive(Clone, Copy, Debug, Default)]
pub struct Eyes {
    expression: Option<Expression>,
    rhd: Option<bool>,
    draw_time: f64,
    model_frame: Option<u32>,
    model_progress: f64,
}
impl Eyes {
    pub fn update(&mut self, sample: Sample<'_>) -> Frame {
        let now = sample.now;
        if sample.driver_fresh && self.model_frame != Some(sample.frame_id) {
            (self.model_frame, self.model_progress) = (Some(sample.frame_id), now);
        }
        // Fresh publications of a stalled model frame are not a live face.
        let driver_fresh = sample.driver_fresh && now - self.model_progress < MAX_AGE;
        let (kind, label) = policy::state(policy::Input {
            monitoring_fresh: sample.monitoring_fresh,
            camera_unavailable: sample.camera_unavailable,
            driver_fresh,
            face_detected: sample.face_detected,
            distracted: sample.distracted,
            lockout: sample.lockout,
            wheel_policy: sample.wheel_policy,
        });
        let animate = sample.monitoring_fresh
            && driver_fresh
            && !sample.camera_unavailable
            && sample.face_detected
            && matches!(kind, "tracking" | "warning");
        self.expression = if animate {
            let restart = self.rhd != Some(sample.rhd) || now - self.draw_time >= MAX_AGE;
            self.rhd = Some(sample.rhd);
            Some(smooth(
                self.expression.filter(|_| !restart),
                expression(&sample.driver),
                now - self.draw_time,
            ))
        } else {
            // Never retain a reassuring pose after lost or stale data.
            None
        };
        self.draw_time = now;
        let eyes_known = self
            .expression
            .is_some_and(|eyes| eyes.left_known || eyes.right_known);
        Frame {
            kind,
            label: if kind == "tracking" && !eyes_known {
                "DM EYES?"
            } else {
                label
            },
            expression: self.expression,
        }
    }
}

pub fn tint(kind: &str) -> u32 {
    match kind {
        "tracking" => PEARL,
        "warning" => WARNING,
        "wheel" => HANDS,
        _ => UNKNOWN,
    }
}

/// Height of the label strip and its font size.
pub fn label_metrics(compact: bool) -> (f64, f64) {
    if compact {
        (16.0, 11.0)
    } else {
        (32.0, 21.0)
    }
}

/// raylib calls of the source's `_render`, in draw order.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Shape {
    /// DrawRectangleRounded with roundness 1; `rect` is x, y, width, height.
    Rounded {
        rect: [f64; 4],
        segments: i32,
        color: u32,
    },
    Circle {
        center: [f64; 2],
        radius: f64,
        color: u32,
    },
    CircleLines {
        center: [f64; 2],
        radius: f64,
        color: u32,
    },
    Line {
        from: [f64; 2],
        to: [f64; 2],
        thick: f64,
        color: u32,
    },
}

/// The character inside the preview rect (`policy::rect`), without its label.
pub fn shapes(frame: &Frame, [x, y, width, height]: [f64; 4], compact: bool) -> Vec<Shape> {
    let color = tint(frame.kind);
    let label_h = label_metrics(compact).0;
    // Keep the existing eye size in the shallower C4 slot. Only the
    // unused space above/below the eyes and label changes.
    let (scale, center) = if compact {
        ((width / 146.).min((height - label_h) / 84.), 0.54)
    } else {
        ((width / 154.).min((height - label_h - 8.) / 90.), 0.47)
    };
    let (cx, cy) = (x + width / 2., y + (height - label_h) * center);
    let mut shapes = Vec::new();
    if frame.kind == "wheel" {
        let radius = 24.0 * scale;
        shapes.push(Shape::CircleLines {
            center: [cx, cy],
            radius,
            color,
        });
        for (dx, dy) in [(-0.9, -0.2), (0.9, -0.2), (0.0, 0.9)] {
            shapes.push(Shape::Line {
                from: [cx, cy],
                to: [cx + dx * radius, cy + dy * radius],
                thick: (2.0 * scale).max(1.0),
                color,
            });
        }
        return shapes;
    }
    for left in [true, false] {
        let side = if left { -1.0 } else { 1.0 };
        let ex = cx + side * 29.0 * scale;
        let eye = frame.expression.filter(|eyes| {
            if left {
                eyes.left_known
            } else {
                eyes.right_known
            }
        });
        let openness = eye.map_or(0.08, |eyes| {
            if left {
                eyes.left_open
            } else {
                eyes.right_open
            }
        });
        let (w, h) = (42.0 * scale, (54.0 * openness).max(4.0) * scale);
        // Only the eyes get a narrow dark silhouette; there is no camera or card box.
        shapes.push(Shape::Rounded {
            rect: [
                ex - w / 2.0 - scale,
                cy - h / 2.0 - scale,
                w + 2.0 * scale,
                h + 2.0 * scale,
            ],
            segments: 12,
            color: SHADOW,
        });
        shapes.push(Shape::Rounded {
            rect: [ex - w / 2.0, cy - h / 2.0, w, h],
            segments: 12,
            color: if eye.is_some() || color == WARNING {
                color
            } else {
                UNKNOWN
            },
        });
        if let Some(eyes) = eye.filter(|_| openness > 0.22) {
            let (pw, ph) = (w * 0.43, h * 0.48);
            let (px, py) = (ex + eyes.x * w * 0.16, cy + eyes.y * h * 0.12);
            shapes.push(Shape::Rounded {
                rect: [px - pw / 2.0, py - ph / 2.0, pw, ph],
                segments: 10,
                color: PUPIL,
            });
            shapes.push(Shape::Circle {
                center: [px + pw * 0.16, py - ph * 0.2],
                radius: pw.min(ph) * 0.14,
                color: PEARL,
            });
        }
        if frame.kind == "warning" {
            // Brows slope down toward the nose.
            let tilt = -side * 3.0;
            shapes.push(Shape::Line {
                from: [ex - 14.0 * scale, cy - (35.0 + tilt) * scale],
                to: [ex + 14.0 * scale, cy - (35.0 - tilt) * scale],
                thick: (3.0 * scale).max(2.0),
                color,
            });
        }
    }
    shapes
}

#[cfg(test)]
mod tests {
    //! selfdrive/ui/tests/test_dm_preview.py.
    use super::super::policy;
    use super::*;

    const STD: [f64; 3] = [0.1; 3];
    const LEFT: [f64; 3] = [0.0, -0.3, 0.0];
    const RIGHT: [f64; 3] = [0.0, 0.3, 0.0];

    fn driver(orientation: &[f64]) -> Driver<'_> {
        Driver {
            orientation,
            orientation_std: &STD,
            left_eye: 1.0,
            right_eye: 1.0,
            left_blink: 0.0,
            right_blink: 0.0,
            sunglasses: 0.0,
        }
    }

    fn sample(now: f64) -> Sample<'static> {
        Sample {
            now,
            monitoring_fresh: true,
            driver_fresh: true,
            frame_id: 100,
            camera_unavailable: false,
            face_detected: true,
            distracted: false,
            lockout: false,
            wheel_policy: false,
            rhd: false,
            driver: driver(&LEFT),
        }
    }

    fn input() -> policy::Input {
        policy::Input {
            monitoring_fresh: true,
            camera_unavailable: false,
            driver_fresh: true,
            face_detected: true,
            distracted: false,
            lockout: false,
            wheel_policy: false,
        }
    }

    #[test]
    fn status_does_not_claim_valid_camera_or_attention() {
        let cases: [(fn(&mut policy::Input), &str); 9] = [
            (|_| {}, "tracking"),
            (
                |input| (input.monitoring_fresh, input.camera_unavailable) = (false, true),
                "waiting",
            ),
            (
                |input| (input.camera_unavailable, input.driver_fresh) = (true, false),
                "wheel",
            ),
            (|input| input.driver_fresh = false, "waiting"),
            (|input| input.face_detected = false, "searching"),
            (|input| input.distracted = true, "warning"),
            (
                |input| (input.lockout, input.camera_unavailable) = (true, true),
                "warning",
            ),
            (|input| input.wheel_policy = true, "wheel"),
            (
                |input| (input.distracted, input.wheel_policy) = (true, true),
                "warning",
            ),
        ];
        for (index, (change, kind)) in cases.iter().enumerate() {
            let mut value = input();
            change(&mut value);
            assert_eq!(policy::state(value).0, *kind, "{index}");
        }
    }

    #[test]
    fn freshness_boundaries() {
        for (stamp, fresh) in [
            (10.0, true),
            (9.51, true),
            (9.5, false),
            (0.0, false),
            (11.0, false),
            (f64::NAN, false),
        ] {
            assert_eq!(policy::sample_fresh(10.0, stamp), fresh, "{stamp}");
        }
    }

    #[test]
    fn layout_respects_existing_panels_and_parent_offsets() {
        let [x, y, w, h] = policy::rect(300.0, 30.0, 1830.0, 1020.0, false);
        assert!(x + w < 300.0 + 350.0 && y > 30.0 + 190.0 && y + h < 30.0 + 600.0);
        let [x, y, w, h] = policy::rect(536.0, 0.0, 536.0, 240.0, true);
        assert_eq!((w, h), (76., 62.));
        assert_eq!(x + w * 0.5, 536. + 438.);
        assert!(x + w <= 536. + 476.);
        assert_eq!((y, y + h), (46., 108.));
    }

    #[test]
    fn pose_is_bounded_mirrored_head_direction_and_blinks_are_independent() {
        let mut value = driver(&[1.0, 1.0, 0.0]);
        value.left_blink = 1.0;
        let pose = expression(&value);
        assert_eq!((pose.x, pose.y), (-1.0, 1.0));
        assert_eq!((pose.left_open, pose.right_open), (0.08, 1.0));
        assert!(pose.left_known && pose.right_known);
        let mut value = driver(&[-1.0, -1.0, 0.0]);
        value.right_blink = 1.0;
        let pose = expression(&value);
        assert_eq!((pose.x, pose.y), (1.0, -1.0));
        assert_eq!((pose.left_open, pose.right_open), (1.0, 0.08));
        // the cereal float32 values of the source's list-reader test
        let pose = expression(&driver(&[f64::from(0.1_f32), f64::from(-0.2_f32), 0.0]));
        assert!((pose.x - 1.0 / 3.0).abs() < 1e-6 && (pose.y - 0.2).abs() < 1e-6);
    }

    #[test]
    fn uncertain_pose_cannot_move_pupils() {
        let pose: [f64; 3] = [1.0, 1.0, 0.0];
        let cases: [(&[f64], &[f64]); 8] = [
            (&[], &STD),
            (&[0.0], &STD),
            (&[f64::NAN, 0.0, 0.0], &STD),
            (&[0.0, f64::INFINITY, 0.0], &STD),
            (&pose, &[]),
            (&pose, &[0.3, 0.1, 0.1]),
            (&pose, &[-0.1, 0.1, 0.1]),
            (&pose, &[0.1, f64::NAN, 0.1]),
        ];
        for (orientation, orientation_std) in cases {
            let mut value = driver(orientation);
            value.orientation_std = orientation_std;
            let pose = expression(&value);
            assert_eq!(
                (pose.x, pose.y),
                (0.0, 0.0),
                "{orientation:?} {orientation_std:?}"
            );
        }
    }

    #[test]
    fn unreliable_eyes_do_not_invent_a_blink() {
        let set: [fn(&mut Driver<'_>); 9] = [
            |driver| driver.left_eye = 0.65,
            |driver| driver.left_eye = f64::NAN,
            |driver| driver.left_eye = 1.1,
            |driver| driver.left_blink = f64::NAN,
            |driver| driver.left_blink = -0.1,
            |driver| driver.left_blink = 1.1,
            |driver| driver.sunglasses = 0.9,
            |driver| driver.sunglasses = f64::NAN,
            |driver| driver.sunglasses = -0.1,
        ];
        for (index, change) in set.iter().enumerate() {
            let mut value = driver(&LEFT);
            change(&mut value);
            let pose = expression(&value);
            assert!(!pose.left_known, "{index}");
            assert_eq!(pose.left_open, 1.0, "{index}");
        }
    }

    #[test]
    fn smoothing_keeps_real_blinks_and_immediately_invalidates_unknown_eyes() {
        let opened = expression(&driver(&[0.0; 3]));
        let mut value = driver(&[0.0; 3]);
        (value.left_blink, value.right_blink) = (1.0, 1.0);
        let closed = expression(&value);
        let blink = smooth(Some(opened), closed, 0.05);
        assert!(blink.left_open < 0.15 && blink.right_open < 0.15);
        let reopening = smooth(Some(blink), opened, 0.05);
        assert!(blink.left_open < reopening.left_open && reopening.left_open < 1.0);
        let mut value = driver(&[0.0; 3]);
        value.left_eye = 0.0;
        let unknown = smooth(Some(opened), expression(&value), 0.001);
        assert!(!unknown.left_known && unknown.right_known);
        assert_eq!(smooth(None, closed, 0.0), closed);
        // No decorative blinks.
        assert_eq!(smooth(Some(opened), opened, 100.0), opened);
    }

    #[test]
    fn pearl_eyes_are_passive_without_camera_or_box() {
        for (compact, parent) in [
            (true, [0.0, 0.0, 536.0, 240.0]),
            (false, [0.0, 0.0, 2160.0, 1080.0]),
        ] {
            let frame = Eyes::default().update(sample(10.0));
            assert_eq!(frame.label, "DM FACE");
            assert!(frame.expression.is_some_and(|eyes| eyes.left_known));
            let [x, y, w, h] = policy::rect(parent[0], parent[1], parent[2], parent[3], compact);
            let drawn = shapes(&frame, [x, y, w, h], compact);
            let rounded: Vec<_> = drawn
                .iter()
                .filter_map(|shape| match shape {
                    Shape::Rounded { rect, color, .. } => Some((*rect, *color)),
                    _ => None,
                })
                .collect();
            // two silhouettes, two eyes, two pupils; plus the two glints
            assert_eq!((rounded.len(), drawn.len()), (6, 8));
            assert_eq!(rounded[1].1, color(244, 237, 223, 255));
            for ([rx, ry, rw, rh], _) in rounded {
                assert!(x <= rx && rw > 0.0 && rx + rw <= x + w);
                assert!(y <= ry && rh > 0.0 && ry + rh <= y + h);
            }
        }
    }

    #[test]
    fn stalled_model_frame_drops_pose_even_with_fresh_publications() {
        let mut eyes = Eyes::default();
        eyes.update(sample(10.0));
        let frame = eyes.update(sample(10.5));
        assert_eq!((frame.expression, frame.label), (None, "DM CHECK"));
        let mut next = sample(10.5);
        next.frame_id += 1;
        let frame = eyes.update(next);
        assert!(frame.expression.is_some() && frame.label == "DM FACE");
    }

    #[test]
    fn camera_failure_wheel_policy_and_recovery() {
        let mut eyes = Eyes::default();
        let mut value = sample(10.0);
        value.camera_unavailable = true;
        let frame = eyes.update(value);
        assert_eq!((frame.expression, frame.label), (None, "DM HANDS"));
        value.camera_unavailable = false;
        value.wheel_policy = true;
        let frame = eyes.update(value);
        assert_eq!((frame.expression, frame.label), (None, "DM HANDS"));
        let wheel = shapes(&frame, policy::rect(0.0, 0.0, 536.0, 240.0, true), true);
        assert!(matches!(wheel[0], Shape::CircleLines { color: HANDS, .. }));
        assert_eq!(wheel.len(), 4);
        let frame = eyes.update(sample(10.0));
        assert!(frame.expression.is_some() && frame.label == "DM FACE");
    }

    #[test]
    fn rhd_selection_lost_face_and_eye_confidence() {
        let mut eyes = Eyes::default();
        assert!(eyes
            .update(sample(10.0))
            .expression
            .is_some_and(|eyes| eyes.x > 0.0));
        let mut value = sample(10.0);
        (value.rhd, value.driver) = (true, driver(&RIGHT));
        // the other seat starts over instead of blending from this one
        assert!(eyes
            .update(value)
            .expression
            .is_some_and(|eyes| eyes.x < 0.0));
        value.face_detected = false;
        let frame = eyes.update(value);
        assert_eq!((frame.expression, frame.label), (None, "DM FACE?"));
        value.face_detected = true;
        value.driver.sunglasses = 1.0;
        let frame = eyes.update(value);
        assert!(frame.expression.is_some_and(|eyes| !eyes.left_known));
        assert_eq!(frame.label, "DM EYES?");
        // unknown eyes: grey slits, no pupil
        let drawn = shapes(&frame, policy::rect(0.0, 0.0, 536.0, 240.0, true), true);
        assert_eq!(drawn.len(), 4);
        assert!(matches!(drawn[1], Shape::Rounded { color: UNKNOWN, .. }));
    }

    #[test]
    fn bad_data_never_retains_live_eyes() {
        for stale in [true, false] {
            let mut eyes = Eyes::default();
            eyes.update(sample(10.0));
            let mut value = sample(10.0);
            (value.monitoring_fresh, value.driver_fresh) = (!stale, stale);
            let frame = eyes.update(value);
            assert_eq!((frame.expression, frame.label), (None, "DM CHECK"));
        }
    }

    #[test]
    fn warning_and_lockout_take_precedence() {
        let mut eyes = Eyes::default();
        let mut value = sample(10.0);
        value.distracted = true;
        let frame = eyes.update(value);
        assert_eq!(frame.label, "DM ALERT");
        let drawn = shapes(&frame, policy::rect(0.0, 0.0, 536.0, 240.0, true), true);
        let brows = drawn
            .iter()
            .filter(|shape| matches!(shape, Shape::Line { color: WARNING, .. }));
        assert_eq!(brows.count(), 2);
        (value.lockout, value.camera_unavailable) = (true, true);
        let frame = eyes.update(value);
        assert_eq!((frame.expression, frame.label), (None, "DM LIMIT"));
    }

    #[test]
    fn reset_and_pause_do_not_blend_with_the_old_pose() {
        let mut eyes = Eyes::default();
        eyes.update(sample(10.0));
        let mut value = sample(10.0);
        value.driver = driver(&RIGHT);
        // same instant, no reset: the pose has not moved yet
        assert!(eyes
            .update(value)
            .expression
            .is_some_and(|eyes| eyes.x > 0.0));
        // a new drive or a hidden preview resets the state
        assert!(Eyes::default()
            .update(value)
            .expression
            .is_some_and(|eyes| eyes.x < 0.0));
        // so does half a second without a draw
        value.now = 10.5;
        value.frame_id += 1;
        assert!(eyes
            .update(value)
            .expression
            .is_some_and(|eyes| eyes.x < 0.0));
    }
}
