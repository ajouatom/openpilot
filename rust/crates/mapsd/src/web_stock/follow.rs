//! A north-up, road-only display layer. A single atomic snapshot keeps the
//! camera, route and maneuver together. Never read or written by model output.
use super::{preview, MapRenderer, Position, TurnNotice, SIZE};
use openpilot_mapsd::{display::EGO_FRACTION, renderer::mercator};

pub(super) struct Backdrop {
    anchor: Position,
    width: f64,
    created: f64,
    png: Vec<u8>,
    complete: bool,
    previous: Option<(String, [f64; 2], f64)>,
}

fn offset(anchor: Position, [lng, lat]: [f64; 2]) -> [f64; 2] {
    let [x, y] = mercator(lng, lat);
    let [ax, ay] = mercator(anchor.longitude, anchor.latitude);
    let m = 40_075_016.685_578_49 * anchor.latitude.to_radians().cos();
    [(x - ax + 0.5).rem_euclid(1.) - 0.5, y - ay].map(|v| (v * m * 10.).round() / 10.)
}

impl Backdrop {
    fn id(&self, lifetime: u64) -> String {
        format!("{lifetime}-{:.0}", self.created * 1e9)
    }

    fn fits(&self, pose: Position, view: f64, now: f64) -> bool {
        let [dx, dy] = offset(self.anchor, [pose.longitude, pose.latitude]);
        let age = now - self.created;
        age >= 0.
            && age < if self.complete { 5. } else { 1. }
            && view >= self.width * 0.25
            && dx.hypot(dy) + view * EGO_FRACTION.hypot(0.5) < self.width * 0.5
    }
}

#[allow(clippy::too_many_arguments)]
pub(super) fn pack(
    cache: &mut Option<Backdrop>,
    renderer: &mut MapRenderer,
    pose: Position,
    view: f64,
    points: &[[f64; 2]],
    turn: Option<TurnNotice>,
    failure: Option<&str>,
    lifetime: u64,
    now: f64,
    valid_until: f64,
    mut legacy: Vec<u8>,
) -> Vec<u8> {
    if !cache.as_ref().is_some_and(|b| b.fits(pose, view, now)) {
        let width = 2.2 * view;
        let Ok(image) = renderer.follow_background(pose, width) else {
            return legacy;
        };
        if !image.road_distance.is_finite()
            || image.road_distance > 100.
            || !image.image.iter().any(|&p| p != 0)
        {
            return legacy;
        }
        let Ok(png) = preview::encode_gray(&image.image, SIZE as u32, SIZE as u32) else {
            return legacy;
        };
        // A relative change of origin lets the browser rebase its camera
        // across tile changes without disclosing absolute coordinates.
        let previous = cache.as_ref().map(|old| {
            (
                old.id(lifetime),
                offset(pose, [old.anchor.longitude, old.anchor.latitude]),
                pose.latitude.to_radians().cos() / old.anchor.latitude.to_radians().cos(),
            )
        });
        *cache = Some(Backdrop {
            previous,
            anchor: pose,
            width,
            created: now,
            png,
            complete: image.complete,
        });
    }
    let Some(b) = cache.as_ref() else {
        return legacy;
    };
    let route: Vec<_> = points.iter().map(|p| offset(b.anchor, *p)).collect();
    let data = serde_json::json!({
        "id":b.id(lifetime), "previous":b.previous, "at":now, "until":valid_until,
        "position":offset(b.anchor,[pose.longitude,pose.latitude]), "bearing":pose.bearing,
        "width":b.width, "view":view, "ego":EGO_FRACTION, "route":route,
        "label":turn.map(TurnNotice::label), "reason":failure
    });
    let Ok(json) = serde_json::to_vec(&data) else {
        return legacy;
    };
    // Append layers after the original PNG. Older viewers can still decode it.
    let len = legacy.len() as u32;
    legacy.extend_from_slice(&b.png);
    legacy.extend_from_slice(&json);
    legacy.extend_from_slice(&len.to_le_bytes());
    legacy.extend_from_slice(&(b.png.len() as u32).to_le_bytes());
    legacy.extend_from_slice(b"FOL1");
    legacy
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn relative_display_coordinates_and_visible_radius() {
        let anchor = Position {
            longitude: 127.,
            latitude: 37.,
            bearing: 90.,
        };
        let bg = Backdrop {
            previous: None,
            anchor,
            width: 660.,
            created: 10.,
            png: vec![],
            complete: true,
        };
        assert!(bg.fits(anchor, 300., 11.));
        assert!(!bg.fits(anchor, 500., 11.));
        assert!(!bg.fits(anchor, 300., 16.));
        let [x, y] = offset(anchor, [127.001, 37.001]);
        assert!((x - 89.).abs() < 1. && (y + 111.).abs() < 1.);
        assert!(!bg.fits(
            Position {
                longitude: 127.001,
                ..anchor
            },
            300.,
            11.
        ));
    }
    #[test]
    fn no_tiles_fall_back_to_the_exact_legacy_png() {
        let anchor = Position {
            longitude: 127.,
            latitude: 37.,
            bearing: 0.,
        };
        assert_eq!(
            pack(
                &mut None,
                &mut MapRenderer::default(),
                anchor,
                300.,
                &[],
                None,
                None,
                1,
                10.,
                12.,
                vec![42]
            ),
            vec![42]
        );
    }
}
