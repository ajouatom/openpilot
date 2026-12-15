//! TMAP lane guidance (carrotNavi.laneCurrent) above the turn card, C3 only
//! (carrot onroad/hud_renderer.py `_draw_lane_info_hud`).
use super::*;
use crate::paint::color;

/// Arrow strokes per TMAP laneTurnInfo bit (not nTBTTurnType codes), in
/// units of half the arrow size; the last point is the tip.
const PATHS: [(i16, &[(f64, f64)]); 6] = [
    (
        0x01,
        &[(0.45, 1.0), (0.45, -0.45), (-0.45, -0.45), (-0.45, 0.55)],
    ), // U-turn
    (0x02, &[(0.0, 1.0), (0.0, -0.15), (-1.0, -0.15)]), // left turn
    (0x04, &[(0.0, 1.0), (0.0, 0.0), (-1.0, -1.0)]),    // toward left
    (0x08, &[(0.0, 1.0), (0.0, -1.0)]),                 // straight
    (0x10, &[(0.0, 1.0), (0.0, 0.0), (1.0, -1.0)]),     // toward right
    (0x20, &[(0.0, 1.0), (0.0, -0.15), (1.0, -0.15)]),  // right turn
];

/// `[fill, outline, arrow]` of one lane: recommended (etcInfo 0x80) green,
/// available blue, otherwise grey. A lane is available when every
/// laneAvailable direction bit is one of its laneTurnInfo bits.
fn lane_colors(turn: Option<i16>, available: i16, etc: i16) -> [u32; 3] {
    let open = turn.is_some_and(|turn| {
        (1..=0x3f).contains(&turn) && (1..=0x3f).contains(&available) && available & !turn == 0
    });
    if open && (0..=0xff).contains(&etc) && etc & 0x80 != 0 {
        [
            color(125, 225, 145, 195),
            color(90, 230, 120, 240),
            color(255, 255, 255, 255),
        ]
    } else if open {
        [
            color(95, 185, 255, 185),
            color(135, 210, 255, 240),
            color(255, 255, 255, 255),
        ]
    } else {
        // A lane without a turn code gets a fainter arrow.
        let alpha = if turn.is_some() { 180 } else { 140 };
        [
            color(105, 112, 125, 165),
            color(150, 158, 170, 200),
            color(210, 215, 225, alpha),
        ]
    }
}

/// `_draw_lane_arrow`: one arrow per set direction bit, a dash for none.
fn arrow(
    draw: &mut dyn Draw,
    turn: Option<i16>,
    [cx, cy]: [f64; 2],
    size: f64,
    tint: u32,
) -> Result<(), Error> {
    let half = size * 0.34;
    let stroke = math::float((size * 0.10).max(2.5));
    let head = (size * 0.24).max(5.0);
    let at = |[x, y]: [f64; 2]| Point {
        x: math::float(x),
        y: math::float(y),
    };
    let Some(code) = turn.filter(|code| (1..=0x3f).contains(code)) else {
        return draw.line(
            at([cx - half * 0.55, cy]),
            at([cx + half * 0.55, cy]),
            stroke,
            tint,
        );
    };
    for (bit, path) in PATHS {
        if code & bit == 0 {
            continue;
        }
        let mut points: Vec<[f64; 2]> = path
            .iter()
            .map(|(x, y)| [cx + x * half, cy + y * half])
            .collect();
        let (tip, previous) = (points[points.len() - 1], points[points.len() - 2]);
        let (dx, dy) = (tip[0] - previous[0], tip[1] - previous[1]);
        let length = dx.hypot(dy);
        let (ux, uy) = (dx / length, dy / length);
        let base = [tip[0] - ux * head, tip[1] - uy * head];
        let last = points.len() - 1;
        points[last] = base;
        for pair in points.windows(2) {
            draw.line(at(pair[0]), at(pair[1]), stroke, tint)?;
        }
        // Counter-clockwise on screen, including the down-facing U-turn.
        draw.triangle_strip(
            &[
                at(tip),
                at([base[0] + uy * head * 0.55, base[1] - ux * head * 0.55]),
                at([base[0] - uy * head * 0.55, base[1] + ux * head * 0.55]),
            ],
            tint,
        )?;
    }
    Ok(())
}

impl Hud {
    pub(super) fn lanes(&self, draw: &mut dyn Draw) -> Result<(), Error> {
        let rect = self.state.rect;
        if rect.width < 1200.0 {
            return Ok(());
        }
        let sm = self.context.messages.borrow();
        let topic = sm.state.topic("carrotNavi").map_err(crate::Error::from)?;
        let navi = messages::carrot_navi(&sm.state)?;
        let lane = navi.get_lane_current().map_err(crate::Error::from)?;
        let turns = lane.get_turn_info().map_err(crate::Error::from)?;
        let available = lane.get_available().map_err(crate::Error::from)?;
        let etc = lane.get_etc_info().map_err(crate::Error::from)?;
        let count = lane.get_count();
        // Items need not advance for on-change delivery: judge the publisher
        // heartbeat, and honour explicit clears and disconnects.
        let age = (self.context.now_monotonic)() - topic.receive_time;
        if !navi.get_connected()
            || !lane.get_meta().map_err(crate::Error::from)?.get_present()
            || !lane.get_visible()
            || !(topic.receive_time > 0.0 && (0.0..=5.0).contains(&age))
            || !topic.valid
            || !(1..=16).contains(&count)
            || [turns.len(), available.len(), etc.len()]
                .into_iter()
                .any(|len| i64::from(len) > i64::from(count))
        {
            return Ok(());
        }
        let man = messages::carrot_man(&sm.state)?;
        let turn_card = man.get_n_go_pos_dist() > 0 && man.get_n_go_pos_time() > 0;
        let [x, y, width, height] = [rect.x, rect.y, rect.width, rect.height].map(f64::from);
        let (panel_w, panel_h) = (790.0_f64.min(width - 515.0), 104.0);
        let panel_x = (x + width - panel_w - 10.0).trunc();
        // Keep clear of the lower HUD/TPMS band even without a turn card.
        let lower_top = y + height - if turn_card { 310.0 } else { 230.0 };
        let panel_y = (lower_top - 12.0 - panel_h).trunc();
        if panel_y < y + 300.0 {
            return Ok(());
        }
        Self::box_(
            draw,
            Rect {
                x: math::float(panel_x),
                y: math::float(panel_y),
                width: math::float(panel_w),
                height: math::float(panel_h),
            },
            color(0, 0, 0, 120),
            (math::float(20.0 / panel_h), 10, 2.0, common::WHITE),
        )?;
        let lanes = f64::from(count);
        let (area_x, area_w, gap, cell_h) = (panel_x + 16.0, panel_w - 150.0, 8.0, 78.0);
        let cell_w = 68.0_f64.min((area_w - gap * (lanes - 1.0)) / lanes);
        let start = area_x + (area_w - (cell_w * lanes + gap * (lanes - 1.0))) * 0.5;
        let cell_y = panel_y + (panel_h - cell_h) * 0.5;
        for index in 0..u32::from(count.unsigned_abs()) {
            let turn = (index < turns.len()).then(|| turns.get(index));
            let open = if index < available.len() {
                available.get(index)
            } else {
                0
            };
            let extra = if index < etc.len() { etc.get(index) } else { 0 };
            let [fill, outline, tint] = lane_colors(turn, open, extra);
            let cell_x = start + f64::from(index) * (cell_w + gap);
            Self::box_(
                draw,
                Rect {
                    x: math::float(cell_x),
                    y: math::float(cell_y),
                    width: math::float(cell_w),
                    height: math::float(cell_h),
                },
                fill,
                (math::float(12.0 / cell_h), 8, 2.0, outline),
            )?;
            arrow(
                draw,
                turn,
                [cell_x + cell_w * 0.5, cell_y + cell_h * 0.5],
                cell_w.min(cell_h) * 0.65,
                tint,
            )?;
        }
        // currentLane has no documented index base: no ego-lane highlight.
        Self::text(
            draw,
            &format!("-/{count}"),
            [panel_x + panel_w - 74.0, panel_y + panel_h * 0.5 + 22.0],
            42.0,
            common::WHITE,
            [2.0, 4.0],
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lane_colours_follow_tmap_flags() {
        let green = color(125, 225, 145, 195);
        let blue = color(95, 185, 255, 185);
        let grey = color(105, 112, 125, 165);
        // Straight lane, straight available, recommended.
        assert_eq!(lane_colors(Some(0x08), 0x08, 0x80)[0], green);
        // Straight or toward-left lane where straight is available.
        assert_eq!(lane_colors(Some(0x0c), 0x08, 0)[0], blue);
        // Available direction the lane does not have: not available.
        assert_eq!(lane_colors(Some(0x08), 0x10, 0x80)[0], grey);
        assert_eq!(lane_colors(Some(0x08), 0, 0)[2], color(210, 215, 225, 180));
        // No turn code: grey with a fainter arrow.
        let faint = [grey, color(150, 158, 170, 200), color(210, 215, 225, 140)];
        assert_eq!(lane_colors(None, 0x08, 0x80), faint);
    }
}
