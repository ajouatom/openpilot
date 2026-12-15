//! MICI draws DM in the full viewport, then paints a narrower cached HUD over it.
//! Reserve the entire inset (including its status line) even when DM is hidden.
use openpilot_ui_framework::geometry::Rect;

pub(crate) const RIGHT_GUTTER: f32 = 60.;
pub(crate) const SLOT_WIDTH: f64 = 44.;
pub(crate) const CRUISE_WIDTH: f64 = 64.;
pub(crate) const SLOT_HEIGHT: f64 = 41.;
pub(crate) const MODE_WIDTH: f64 = 103.;

/// Reserve a gap for the driving mode, including long hold labels. Keep the
/// right edge of the junction fixed, short of the debug and Jetson column.
pub(crate) fn junction_cell(x: f64, mode_width: f64) -> (f64, f64) {
    let left = x + (5. + mode_width + 10.).max(79.);
    let right = x + 223.;
    ((left + right) / 2., right - left)
}

pub(crate) fn driver_inset(hud: Rect) -> [f64; 4] {
    crate::onroad::driver_preview::policy::rect(
        hud.x.into(),
        hud.y.into(),
        (hud.width + RIGHT_GUTTER).into(),
        hud.height.into(),
        true,
    )
}

/// Fixed column centers to the left of DM and above the gear. If the viewport
/// can't fit a cell, omit that hint rather than overpainting the cruise speed.
pub(crate) fn speed_cells(hud: Rect, cruise_x: f64, gear_y: f64) -> [Option<[f64; 2]>; 2] {
    let [left, ..] = driver_inset(hud);
    let curve_x = left - 7. - SLOT_WIDTH / 2.;
    [curve_x - SLOT_WIDTH - 6., curve_x].map(|x| {
        (x - SLOT_WIDTH / 2. >= cruise_x + CRUISE_WIDTH / 2. + 5.)
            .then_some([x, gear_y - SLOT_HEIGHT - 7.])
    })
}

/// Align NOO with the camera column. With debug rows, move it up next to
/// those rows, keeping the lower edge and the outline above the driver.
pub(crate) fn noo_corner(hud: Rect, top: f64, height: f64) -> (f64, f64) {
    let [left, y, width, _] = driver_inset(hud);
    (left + width - 2., top.min(y - height - 7.))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn both_speed_cells_and_noo_clear_the_entire_c4_driver_inset() {
        for (x, y) in [(0., 0.), (12., 9.)] {
            let hud = Rect {
                x,
                y,
                width: 536. - RIGHT_GUTTER,
                height: 240.,
            };
            let [left, top, width, height] = driver_inset(hud);
            assert_eq!(
                [left, top, width, height],
                [f64::from(x) + 382., f64::from(y) + 144., 84., 84.]
            );
            let gear = f64::from(y) + 172.;
            let cruise = f64::from(x) + 10. + 307. * 0.76;
            let [reason, curve] = speed_cells(hud, cruise, gear).map(Option::unwrap);
            assert!(reason[0] - SLOT_WIDTH / 2. > cruise + CRUISE_WIDTH / 2.);
            assert!(reason[0] + SLOT_WIDTH + 4. < curve[0]);
            assert!(curve[0] + SLOT_WIDTH / 2. + 4. < left);
            assert!(curve[1] + SLOT_HEIGHT + 4. < gear);
            for requested in [12., 84., 127., 161.] {
                for h in [32., 36., 40.] {
                    let (right, origin) = noo_corner(hud, requested, h);
                    assert!(origin + h + 4. < top);
                    assert!(right - 80. > curve[0] + SLOT_WIDTH / 2. + 4.);
                }
            }
        }
    }

    #[test]
    fn long_hold_labels_and_junctions_have_disjoint_bounds() {
        for width in [0., 43., 75., MODE_WIDTH] {
            let (center, span) = junction_cell(10., width);
            assert!(15. + width + 8. <= center - span / 2.);
            assert!(center + span / 2. <= 233.);
            assert!(span >= 105.);
        }
    }

    #[test]
    fn narrow_hud_does_not_move_hints_into_dm() {
        let hud = Rect {
            x: 0.,
            y: 0.,
            width: 400.,
            height: 240.,
        };
        assert_eq!(speed_cells(hud, 243., 172.), [None, None]);
    }
}
