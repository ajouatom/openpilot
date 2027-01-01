//! Mode 8 (`CLUSTER_SCREEN_MODE_TESLA_WORLDVIEW`): pixel-crafted Tesla FSD-inspired
//! 2D HUD overlay on the `1920 x 480` wide cluster canvas.
#![allow(
    clippy::cast_precision_loss,
    clippy::cast_possible_truncation,
    clippy::too_many_lines
)]
use crate::{
    models::{ClusterUiState, CruiseDisplayState},
    renderer::{
        display, gear::weather, world::tesla::decode_lane_turn_bits, Anchor, ClusterUiRenderer,
        FrameClock, Point, Rect, Result, Ring,
    },
};
use chrono::{FixedOffset, TimeZone, Utc};

const WHITE: [u8; 3] = [244, 247, 252];
const MUTED: [u8; 3] = [148, 156, 170];
const DIM: [u8; 3] = [94, 102, 116];
const GREEN: [u8; 3] = [50, 215, 106];
const BLUE: [u8; 3] = [28, 124, 255];
const SKY: [u8; 3] = [78, 168, 255];
const AMBER: [u8; 3] = [245, 168, 38];
const CRIMSON: [u8; 3] = [228, 36, 72];
const RED_LIGHT: [u8; 3] = [245, 58, 54];
const YELLOW_LIGHT: [u8; 3] = [250, 196, 36];

impl ClusterUiRenderer {
    /// Draws the complete Mode 8 Tesla `WorldView` HUD overlay (called inside scaled 1920x480 space).
    pub(crate) fn draw_tesla_worldview_hud(
        &mut self,
        state: &ClusterUiState,
        clock: FrameClock,
    ) -> Result<()> {
        self.draw_tesla_traffic_light_pill(state)?;
        self.draw_tesla_left_speed_cluster(state)?;
        self.draw_tesla_camera_sign(state)?;
        self.draw_tesla_top_lane_bar(state)?;
        self.draw_tesla_bottom_eta_pill(state, clock.wall_time)?;
        self.draw_tesla_top_right_strip(state, clock.wall_time)?;
        self.draw_tesla_right_navigation(state)?;
        self.draw_tesla_right_context_card(state)?;
        Ok(())
    }

    fn draw_tesla_traffic_light_pill(&mut self, state: &ClusterUiState) -> Result<()> {
        let (red_on, yellow_on, green_on, left_arrow) = resolve_traffic_light(state);
        // Pill container top-left (18, 14) -> 98 x 38 (opaque dark surface)
        self.rounded_rect(
            Rect::new(18.0, 14.0, 98.0, 38.0),
            19.0,
            [20, 23, 30, 255],
            Some([44, 50, 62, 255]),
            1.2,
        )?;

        let cy = 33.0;
        let lenses = [
            (38.0, red_on, RED_LIGHT),
            (67.0, yellow_on, YELLOW_LIGHT),
            (96.0, green_on || left_arrow, GREEN),
        ];
        for (cx, active, col) in lenses {
            if active {
                // Opaque subtle halo tinted toward pill background (no FBO alpha bleed)
                let halo = [
                    (20 + u16::from(col[0]) / 3).min(255) as u8,
                    (23 + u16::from(col[1]) / 3).min(255) as u8,
                    (30 + u16::from(col[2]) / 3).min(255) as u8,
                    255,
                ];
                self.gfx.circle(Point::new(cx, cy), 13.0, halo)?;
                self.gfx.circle(Point::new(cx, cy), 9.5, col)?;
            } else {
                self.gfx.circle(Point::new(cx, cy), 9.0, [48, 53, 64, 255])?;
            }
        }
        if left_arrow {
            // Crisp dark left-arrow carved inside the glowing green lens (CCW winding).
            self.draw_navi_round_line(
                Point::new(100.5, cy),
                Point::new(93.5, cy),
                2.2,
                [8, 18, 12],
            )?;
            self.gfx.triangle(
                Point::new(90.5, cy),
                Point::new(95.5, cy + 4.2),
                Point::new(95.5, cy - 4.2),
                [8, 18, 12],
            )?;
        }
        Ok(())
    }

    fn draw_tesla_left_speed_cluster(&mut self, state: &ClusterUiState) -> Result<()> {
        let ko = self.language == "ko";
        let center_x = 196.0;

        // 1) Road limit + amber badge right above primary speed numeral ("60 [카메라]")
        let limit = state
            .navi_live
            .as_ref()
            .and_then(|n| n.speed.as_ref())
            .and_then(|s| s.sdi_speed_limit_kph.or(s.road_limit_kph))
            .or(state.speed_limit_kph)
            .filter(|&v| v > 0);
        let badge = resolve_speed_badge(state, ko);
        if let Some(limit_v) = limit {
            let limit_text = format!(
                "{:.0}",
                display::display_speed(limit_v as f64, self.is_metric).round()
            );
            let (lw, _) = self.measure_text(&limit_text, 34.0, None)?;
            let top_cy = 74.0;
            if let Some((badge_txt, badge_bg)) = badge {
                let (bw, _) = self.measure_text(badge_txt, 20.0, None)?;
                let pill_w = bw + 20.0;
                let total_w = lw + 12.0 + pill_w;
                let x0 = center_x - total_w * 0.5;
                self.draw_text(&limit_text, x0, top_cy, 34.0, WHITE, Anchor::Left)?;
                self.rounded_rect(
                    Rect::new(x0 + lw + 12.0, top_cy - 16.0, pill_w, 32.0),
                    7.0,
                    [badge_bg[0], badge_bg[1], badge_bg[2], 255],
                    None,
                    0.0,
                )?;
                self.draw_text(
                    badge_txt,
                    x0 + lw + 12.0 + pill_w * 0.5,
                    top_cy,
                    20.0,
                    [16, 18, 22],
                    Anchor::Center,
                )?;
            } else {
                self.draw_text(&limit_text, center_x, top_cy, 34.0, MUTED, Anchor::Center)?;
            }
        }

        // 2) Giant ultra-clean primary speed numeral ("0", "82", ...) — vertically centered at y=174
        let speed_raw = state.display_speed_kph.unwrap_or(state.speed_kph);
        let speed_disp = display::display_speed(speed_raw, self.is_metric)
            .round()
            .max(0.0);
        let speed_str = format!("{speed_disp:.0}");
        self.draw_text(&speed_str, center_x, 174.0, 140.0, WHITE, Anchor::Center)?;

        // 3) Cruise controls row (cy = 286): [v] [^]   80   (steering wheel)
        let row_cy = 286.0;
        let engaged = matches!(state.cruise_display_state, CruiseDisplayState::Engaged);
        let braking = state.brake > 0.05 || state.accel_mps2 < -0.6;
        let accel_on = engaged && !braking;

        // Down chevron circle (decel)
        let decel_fill = if braking {
            [230, 112, 38, 255]
        } else {
            [32, 36, 46, 255]
        };
        let decel_icon = if braking { WHITE } else { [130, 138, 152] };
        self.gfx.circle(Point::new(42.0, row_cy), 20.0, decel_fill)?;
        self.draw_chevron(Point::new(42.0, row_cy), 7.5, false, decel_icon)?;

        // Up chevron circle (accel / active cruise)
        let accel_fill = if accel_on {
            [44, 214, 104, 255]
        } else {
            [32, 36, 46, 255]
        };
        let accel_icon = if accel_on { WHITE } else { [130, 138, 152] };
        if accel_on {
            self.gfx
                .circle(Point::new(94.0, row_cy), 24.0, [18, 62, 36, 255])?;
        }
        self.gfx.circle(Point::new(94.0, row_cy), 20.0, accel_fill)?;
        self.draw_chevron(Point::new(94.0, row_cy), 7.5, true, accel_icon)?;

        // Set cruise speed — aligned on exact same row_cy midline!
        let cruise_text = state
            .cruise_kph
            .filter(|&v| v > 0)
            .map_or_else(
                || "--".into(),
                |v| {
                    format!(
                        "{:.0}",
                        display::display_speed(v as f64, self.is_metric).round()
                    )
                },
            );
        let cruise_col = if engaged { GREEN } else { MUTED };
        self.draw_text(&cruise_text, 200.0, row_cy, 58.0, cruise_col, Anchor::Center)?;

        // Vector Steering Wheel icon (rotated by -steering_angle_deg)
        let lat_on = state.lfa_active.unwrap_or(engaged);
        let wheel_col = if lat_on { GREEN } else { [102, 110, 124] };
        self.draw_steering_wheel(
            Point::new(338.0, row_cy),
            24.0,
            -state.steering_angle_deg.unwrap_or(0.0),
            lat_on,
            wheel_col,
        )?;

        // 4) Horizontal Speed / Speed-Limit Scale Bar (x = 20..388, y = 336)
        let bar_x = 20.0;
        let bar_w = 368.0;
        let bar_y = 336.0;
        let max_scale = if self.is_metric { 200.0 } else { 120.0 };
        self.rounded_rect(
            Rect::new(bar_x, bar_y, bar_w, 5.0),
            2.5,
            [36, 42, 54, 255],
            None,
            0.0,
        )?;
        let speed_frac = (speed_disp / max_scale).clamp(0.0, 1.0);
        if speed_frac > 0.005 {
            let fill_col = if engaged {
                [46, 134, 255, 255]
            } else {
                [140, 152, 170, 255]
            };
            self.rounded_rect(
                Rect::new(bar_x, bar_y, (bar_w * speed_frac).max(6.0), 5.0),
                2.5,
                fill_col,
                None,
                0.0,
            )?;
        }
        // Speed limit red tick
        if let Some(lim) = limit {
            let lim_disp = display::display_speed(lim as f64, self.is_metric);
            let lx = bar_x + bar_w * (lim_disp / max_scale).clamp(0.0, 1.0);
            self.rounded_rect(
                Rect::new(lx - 2.0, bar_y - 4.0, 4.0, 13.0),
                1.5,
                [CRIMSON[0], CRIMSON[1], CRIMSON[2], 255],
                None,
                0.0,
            )?;
        }
        // Cruise set-speed white cursor tick
        if let Some(cruise_v) = state.cruise_kph.filter(|&v| v > 0) {
            let c_disp = display::display_speed(cruise_v as f64, self.is_metric);
            let cx = bar_x + bar_w * (c_disp / max_scale).clamp(0.0, 1.0);
            self.rounded_rect(
                Rect::new(cx - 2.0, bar_y - 5.0, 4.0, 15.0),
                1.5,
                [244, 247, 252, 255],
                None,
                0.0,
            )?;
        }
        // Scale tick labels: 0   50   100   150   200 (cleanly below bar)
        let labels = if self.is_metric {
            ["0", "50", "100", "150", "200"]
        } else {
            ["0", "30", "60", "90", "120"]
        };
        for (i, txt) in labels.iter().enumerate() {
            let frac = (i as f64) / 4.0;
            let anchor = match i {
                0 => Anchor::Left,
                4 => Anchor::Right,
                _ => Anchor::Center,
            };
            self.draw_text(txt, bar_x + bar_w * frac, bar_y + 22.0, 16.0, DIM, anchor)?;
        }

        // 5) 4-Segment Follow Distance / Gap Bar (x = 20..388, y = 384)
        let gap = state.cruise_gap.unwrap_or(3).clamp(1, 4);
        let seg_gap = 10.0;
        let seg_w = (bar_w - seg_gap * 3.0) / 4.0;
        for i in 0..4 {
            let active = (i + 1) <= gap;
            let sx = bar_x + (i as f64) * (seg_w + seg_gap);
            let col = if active {
                [SKY[0], SKY[1], SKY[2], 255]
            } else {
                [38, 43, 54, 255]
            };
            self.rounded_rect(Rect::new(sx, 384.0, seg_w, 13.0), 6.5, col, None, 0.0)?;
        }

        // 6) Bottom-Left Status Label + Right Percentage ("자동주행 / 월드뷰 주행     87%")
        let status_label = resolve_bottom_status_label(state, ko);
        let status_col = if state.worldview_active {
            SKY
        } else if engaged {
            [212, 220, 232]
        } else {
            MUTED
        };
        self.draw_text(status_label, bar_x, 438.0, 25.0, status_col, Anchor::Left)?;

        let pct = resolve_bottom_percent(state);
        if let Some(p) = pct {
            let pct_txt = format!("{p:.0}%");
            self.draw_text(
                &pct_txt,
                bar_x + bar_w,
                438.0,
                29.0,
                WHITE,
                Anchor::Right,
            )?;
        }
        Ok(())
    }

    fn draw_tesla_camera_sign(&mut self, state: &ClusterUiState) -> Result<()> {
        let ko = self.language == "ko";
        let sdi = state.navi_live.as_ref().and_then(|n| n.speed.as_ref());
        let cam_limit = sdi
            .and_then(|s| s.sdi_speed_limit_kph)
            .filter(|&v| v > 0)
            .or_else(|| {
                sdi.filter(|s| s.section_active)
                    .and_then(|s| s.section_speed_limit_kph)
                    .filter(|&v| v > 0)
            })
            .or_else(|| state.speed_limit_kph.filter(|&v| v > 0));
        let cam_dist = sdi
            .and_then(|s| s.sdi_distance_m)
            .filter(|&d| d > 0)
            .or_else(|| {
                sdi.filter(|s| s.section_active)
                    .and_then(|s| s.section_remaining_distance_m)
                    .map(|d| d.round() as i64)
                    .filter(|&d| d > 0)
            });

        let Some(limit_v) = cam_limit else {
            return Ok(());
        };
        let cx = 520.0;
        let cy = 180.0;
        let radius = 64.0;

        // Opaque subtle deep-crimson outer ring + vivid crimson ring + pure white center
        self.gfx
            .circle(Point::new(cx, cy), radius + 3.5, [58, 14, 24, 255])?;
        self.gfx.circle(Point::new(cx, cy), radius, CRIMSON)?;
        self.gfx
            .circle(Point::new(cx, cy), radius - 13.5, [248, 250, 252, 255])?;
        let lim_text = format!(
            "{:.0}",
            display::display_speed(limit_v as f64, self.is_metric).round()
        );
        let text_size = if lim_text.len() >= 3 { 48.0 } else { 60.0 };
        self.draw_text(
            &lim_text,
            cx,
            cy + 2.0,
            text_size,
            [18, 22, 28],
            Anchor::Center,
        )?;

        // Distance & camera type directly underneath sign ("280m" / "과속단속")
        if let Some(dist_m) = cam_dist {
            let dist_txt = format_distance_compact(dist_m, self.is_metric);
            self.draw_text(&dist_txt, cx, cy + 92.0, 42.0, WHITE, Anchor::Center)?;
            let label = resolve_sdi_label(sdi, ko);
            self.draw_text(label, cx, cy + 136.0, 22.0, MUTED, Anchor::Center)?;
        } else {
            let label = if ko { "제한속도" } else { "LIMIT" };
            self.draw_text(label, cx, cy + 96.0, 22.0, MUTED, Anchor::Center)?;
        }
        Ok(())
    }

    fn draw_tesla_top_lane_bar(&mut self, state: &ClusterUiState) -> Result<()> {
        let Some(lane) = state
            .navi_live
            .as_ref()
            .and_then(|n| n.lane_current.as_ref().or_else(|| n.lane_ahead.first()))
        else {
            return Ok(());
        };
        let count = lane
            .count
            .max(i64::try_from(lane.available.len()).unwrap_or(0))
            .max(i64::try_from(lane.turn_info.len()).unwrap_or(0))
            .clamp(0, 7);
        if count <= 0 {
            return Ok(());
        }
        let cell_w = 54.0;
        let cell_h = 60.0;
        let gap = 8.0;
        let total_w = (count as f64) * cell_w + ((count - 1) as f64) * gap;
        let x0 = 960.0 - total_w * 0.5;
        let y0 = 14.0;
        let current = if (1..=count).contains(&lane.current_lane) {
            lane.current_lane - 1
        } else {
            -1
        };

        for idx in 0..count {
            let i = usize::try_from(idx).unwrap_or(0);
            let recommended = lane.available.get(i).is_some_and(|&v| v > 0);
            let turn_code = lane.turn_info.get(i).copied().unwrap_or(2);
            let x = x0 + (idx as f64) * (cell_w + gap);

            if recommended {
                self.rounded_rect(
                    Rect::new(x, y0, cell_w, cell_h),
                    10.0,
                    [BLUE[0], BLUE[1], BLUE[2], 255],
                    Some([82, 162, 255, 255]),
                    1.0,
                )?;
            }
            let arrow_col = if recommended { WHITE } else { [124, 132, 148] };
            self.draw_lane_pill_arrow(x + cell_w * 0.5, y0 + cell_h * 0.5, turn_code, arrow_col)?;

            if idx == current {
                self.rounded_rect(
                    Rect::new(x + 12.0, y0 + cell_h + 4.0, cell_w - 24.0, 3.5),
                    2.0,
                    if recommended {
                        [190, 226, 255, 255]
                    } else {
                        [SKY[0], SKY[1], SKY[2], 255]
                    },
                    None,
                    0.0,
                )?;
            }
        }
        Ok(())
    }

    fn draw_lane_pill_arrow(&mut self, cx: f64, cy: f64, code: i64, col: [u8; 3]) -> Result<()> {
        let (has_left, has_straight, has_right) = decode_lane_turn_bits(code);
        let w = 4.0;
        // Main vertical shaft
        let shaft_x = if has_left && !has_straight && !has_right {
            cx + 4.0
        } else if has_right && !has_straight && !has_left {
            cx - 4.0
        } else {
            cx
        };
        self.draw_navi_round_line(
            Point::new(shaft_x, cy + 17.0),
            Point::new(shaft_x, if has_straight { cy - 10.0 } else { cy - 4.0 }),
            w,
            col,
        )?;
        // Raylib 2D triangles require CCW winding in Y-down screen space!
        if has_straight {
            self.gfx.triangle(
                Point::new(shaft_x, cy - 20.0),
                Point::new(shaft_x - 8.5, cy - 8.5),
                Point::new(shaft_x + 8.5, cy - 8.5),
                col,
            )?;
        }
        if has_left {
            let branch_y = if has_straight { cy - 1.0 } else { cy - 4.0 };
            self.draw_navi_round_line(
                Point::new(shaft_x, branch_y),
                Point::new(shaft_x - 10.0, branch_y),
                w,
                col,
            )?;
            self.gfx.triangle(
                Point::new(shaft_x - 18.0, branch_y),
                Point::new(shaft_x - 8.0, branch_y + 7.5),
                Point::new(shaft_x - 8.0, branch_y - 7.5),
                col,
            )?;
        }
        if has_right {
            let branch_y = if has_straight { cy - 1.0 } else { cy - 4.0 };
            self.draw_navi_round_line(
                Point::new(shaft_x, branch_y),
                Point::new(shaft_x + 10.0, branch_y),
                w,
                col,
            )?;
            self.gfx.triangle(
                Point::new(shaft_x + 18.0, branch_y),
                Point::new(shaft_x + 8.0, branch_y - 7.5),
                Point::new(shaft_x + 8.0, branch_y + 7.5),
                col,
            )?;
        }
        Ok(())
    }

    fn draw_tesla_bottom_eta_pill(
        &mut self,
        state: &ClusterUiState,
        wall_time: f64,
    ) -> Result<()> {
        let ko = self.language == "ko";
        let pill_w = 438.0;
        let pill_h = 54.0;
        let px = 960.0 - pill_w * 0.5;
        let py = 412.0;
        let mid_y = py + pill_h * 0.5;

        self.rounded_rect(
            Rect::new(px, py, pill_w, pill_h),
            14.0,
            [20, 24, 32, 255],
            Some([52, 60, 74, 255]),
            1.2,
        )?;

        if let Some(route) = state
            .navi_live
            .as_ref()
            .and_then(|n| n.route.as_ref())
            .filter(|r| r.remaining_distance_m > 0 || r.remaining_time_s > 0)
        {
            let eta_s = wall_time + (route.remaining_time_s.max(0) as f64);
            let eta_clock = self.format_clock_hm(eta_s);
            let mins = ((route.remaining_time_s as f64) / 60.0).round().max(1.0) as i64;
            let dur = if mins >= 60 {
                if ko {
                    format!("({}시간 {}분)", mins / 60, mins % 60)
                } else {
                    format!("({}h {}m)", mins / 60, mins % 60)
                }
            } else if ko {
                format!("({mins}분)")
            } else {
                format!("({mins}m)")
            };
            let (dist_num, dist_unit) = if self.is_metric {
                if route.remaining_distance_m >= 1000 {
                    (format!("{:.1}", route.remaining_distance_m as f64 / 1000.0), "km")
                } else {
                    (format!("{}", route.remaining_distance_m), "m")
                }
            } else {
                (
                    format!("{:.1}", route.remaining_distance_m as f64 / display::METERS_PER_MILE),
                    "mi",
                )
            };

            let prefix = if ko { "도착" } else { "ETA" };
            self.draw_text(prefix, px + 34.0, mid_y + 1.0, 22.0, MUTED, Anchor::Left)?;
            self.draw_text(&eta_clock, px + 88.0, mid_y, 30.0, WHITE, Anchor::Left)?;
            self.draw_text(&dur, px + 178.0, mid_y + 1.0, 22.0, MUTED, Anchor::Left)?;
            self.draw_text(
                &dist_num,
                px + pill_w - 74.0,
                mid_y,
                30.0,
                WHITE,
                Anchor::Right,
            )?;
            self.draw_text(
                dist_unit,
                px + pill_w - 28.0,
                mid_y + 2.0,
                21.0,
                MUTED,
                Anchor::Right,
            )?;
        } else {
            // Clean WorldView summary pill when driving without active navigation route.
            let mode_txt = if state.worldview_active {
                if ko { "월드뷰 직결" } else { "WorldView Active" }
            } else if state.worldview_connected {
                if ko { "월드뷰 대기" } else { "WorldView Ready" }
            } else if ko {
                "전방 인식 주행"
            } else {
                "Autopilot View"
            };
            let agents = state
                .worldview_n_agents
                .max(u8::try_from(state.detected_vehicles.len()).unwrap_or(0));
            let info = if state.worldview_infer_ms > 0.5 {
                format!("{mode_txt}  ·  {agents}대  ·  {:.0}ms", state.worldview_infer_ms)
            } else if ko {
                format!("{mode_txt}  ·  전방 인식 {agents}대")
            } else {
                format!("{mode_txt}  ·  {agents} Objects")
            };
            self.draw_text(&info, 960.0, mid_y, 24.0, [214, 222, 234], Anchor::Center)?;
        }
        Ok(())
    }

    fn draw_tesla_top_right_strip(
        &mut self,
        state: &ClusterUiState,
        wall_time: f64,
    ) -> Result<()> {
        let cy = 34.0;
        let clock_str = state
            .center_clock_text
            .as_deref()
            .map(str::trim)
            .filter(|t| !t.is_empty())
            .map_or_else(
                || self.format_clock_hm(wall_time),
                |t| {
                    // Trim ":SS" from "HH:MM:SS" so the top-right clock stays crisp ("7:48").
                    let parts: Vec<&str> = t.split(':').collect();
                    if parts.len() >= 2 {
                        let h = parts[0].trim_start_matches('0');
                        let h = if h.is_empty() { "0" } else { h };
                        format!("{h}:{}", parts[1])
                    } else {
                        t.to_owned()
                    }
                },
            );

        // Right-aligned flow from x = 1892 leftward:
        // [⚡ 18%]  |  [🌡 12°]  |  [7:48]
        let mut cursor_x = 1892.0;
        let (cw, _) = self.measure_text(&clock_str, 30.0, None)?;
        self.draw_text(&clock_str, cursor_x, cy, 30.0, WHITE, Anchor::Right)?;
        cursor_x -= cw + 18.0;

        // Ambient weather temperature (fallback: cpu temp)
        let temp_opt = weather::snapshot(state.weather_position)
            .map(|w| w.temp)
            .or(state.cpu_temp_c);
        if let Some(temp_c) = temp_opt {
            self.gfx.line(
                Point::new(cursor_x, cy - 11.0),
                Point::new(cursor_x, cy + 11.0),
                1.5,
                [64, 72, 86, 255],
            )?;
            cursor_x -= 18.0;
            // Draw crisp vector degree ring so font never shows '?' for '°'
            self.gfx.ring(Ring {
                center: Point::new(cursor_x - 3.0, cy - 9.0),
                inner: 2.2,
                outer: 4.0,
                start: 0.0,
                end: 360.0,
                segments: 16,
                color: [WHITE[0], WHITE[1], WHITE[2], 255],
            })?;
            cursor_x -= 10.0;
            let temp_str = format!("{:.0}", temp_c.round());
            let (tw, _) = self.measure_text(&temp_str, 30.0, None)?;
            self.draw_text(&temp_str, cursor_x, cy, 30.0, WHITE, Anchor::Right)?;
            cursor_x -= tw + 16.0;
            self.draw_thermometer_icon(Point::new(cursor_x, cy))?;
            cursor_x -= 22.0;
        }

        // EV Battery SOC / Fuel gauge
        if let Some(soc) = state.fuel_gauge.filter(|v| v.is_finite()) {
            self.gfx.line(
                Point::new(cursor_x, cy - 11.0),
                Point::new(cursor_x, cy + 11.0),
                1.5,
                [64, 72, 86, 255],
            )?;
            cursor_x -= 16.0;
            let soc_pct = soc.round().clamp(0.0, 100.0);
            let soc_str = format!("{soc_pct:.0}%");
            let (sw, _) = self.measure_text(&soc_str, 30.0, None)?;
            self.draw_text(&soc_str, cursor_x, cy, 30.0, WHITE, Anchor::Right)?;
            cursor_x -= sw + 22.0;
            let ring_col = if soc_pct < 20.0 {
                AMBER
            } else {
                GREEN
            };
            self.draw_battery_bolt_icon(Point::new(cursor_x, cy), soc_pct / 100.0, ring_col)?;
        }
        Ok(())
    }

    fn draw_tesla_right_navigation(&mut self, state: &ClusterUiState) -> Result<()> {
        let Some(current) = state
            .navi_live
            .as_ref()
            .and_then(|n| n.current.as_ref())
        else {
            return Ok(());
        };
        let next = state.navi_live.as_ref().and_then(|n| n.next.as_ref());

        // Crisp large white turn arrow on left of TBT block (x=1544, y=132)
        self.draw_clean_turn_arrow(current.turn_type, 1544.0, 132.0, 56.0, WHITE)?;

        // Primary distance ("350 m")
        let (dist_num, dist_unit) = split_distance_parts(current.distance_m, self.is_metric);
        self.draw_text(&dist_num, 1598.0, 118.0, 56.0, WHITE, Anchor::Left)?;
        let (dw, _) = self.measure_text(&dist_num, 56.0, None)?;
        self.draw_text(
            dist_unit,
            1598.0 + dw + 4.0,
            128.0,
            28.0,
            MUTED,
            Anchor::Left,
        )?;

        // Next turn inline preview ("↱ 800m")
        if let Some(nxt) = next.filter(|n| n.distance_m > 0) {
            let nx = 1796.0;
            self.draw_clean_turn_arrow(nxt.turn_type, nx - 10.0, 120.0, 24.0, [212, 220, 232])?;
            let next_dist = format_distance_compact(nxt.distance_m, self.is_metric);
            self.draw_text(&next_dist, nx + 14.0, 120.0, 24.0, WHITE, Anchor::Left)?;
        }

        // Road / direction text ("강변북로 구리 방면")
        let dir_text = first_nonempty(&[
            current.near_direction.as_str(),
            current.road_name.as_str(),
            current.main_text.as_str(),
        ]);
        if !dir_text.is_empty() {
            let clipped = self.ellipsize_text(dir_text, 25.0, 294.0)?;
            self.draw_text(&clipped, 1598.0, 166.0, 25.0, [202, 210, 222], Anchor::Left)?;
        }
        Ok(())
    }

    fn draw_tesla_right_context_card(&mut self, state: &ClusterUiState) -> Result<()> {
        let ko = self.language == "ko";
        // Show one compact, high-value WorldView / Lead telemetry pill below TBT
        // without breaking the serene dark negative space of [Image #1].
        let lead = state.detected_vehicles.iter().find(|v| v.primary);
        let intent_text = match state.worldview_intent {
            1 => Some((if ko { "좌측 차로변경" } else { "Left Lane Change" }, SKY)),
            2 => Some((if ko { "우측 차로변경" } else { "Right Lane Change" }, SKY)),
            3 => Some((if ko { "교차로 좌회전" } else { "Left Turn" }, BLUE)),
            4 => Some((if ko { "교차로 우회전" } else { "Right Turn" }, BLUE)),
            5 => Some((if ko { "정지 / 양보" } else { "Stop / Yield" }, AMBER)),
            _ => None,
        };

        let y = 342.0;
        let x = 1528.0;
        let w = 364.0;
        let h = 46.0;
        let mid_y = y + h * 0.5;
        if let Some((label, accent)) = intent_text {
            self.rounded_rect(
                Rect::new(x, y, w, h),
                12.0,
                [18, 23, 32, 255],
                Some([accent[0], accent[1], accent[2], 255]),
                1.2,
            )?;
            self.gfx.circle(Point::new(x + 22.0, mid_y), 6.0, accent)?;
            self.draw_text(label, x + 40.0, mid_y, 23.0, WHITE, Anchor::Left)?;
        } else if let Some(lead) = lead {
            let dist = format_distance_compact(lead.longitudinal_m.round() as i64, self.is_metric);
            let spd = lead
                .absolute_speed_kph
                .map(|s| {
                    format!(
                        "{:.0} {}",
                        display::display_speed(s.max(0.0), self.is_metric).round(),
                        display::speed_unit(self.is_metric)
                    )
                })
                .unwrap_or_default();
            let line = if ko {
                format!("선행차  {dist}  {spd}")
            } else {
                format!("Lead  {dist}  {spd}")
            };
            self.rounded_rect(
                Rect::new(x, y, w, h),
                12.0,
                [18, 22, 30, 255],
                Some([46, 54, 68, 255]),
                1.0,
            )?;
            self.draw_text(line.trim(), x + 18.0, mid_y, 22.0, [196, 206, 220], Anchor::Left)?;
        }

        // Subtle alignment / NPU footnote at very bottom-right when WorldView is connected
        if state.worldview_connected {
            let align = match state.worldview_align {
                0 => "MAP LOCKED",
                1 => "MAP COARSE",
                _ => "VISION",
            };
            let flash = match state.worldview_flash_state {
                1 => " · 점멸 접근",
                2 => " · 점멸 정지",
                3 => " · 재출발",
                _ => "",
            };
            let note = format!("WV {align}{flash}");
            self.draw_text(&note, 1892.0, 438.0, 18.0, DIM, Anchor::Right)?;
        }
        Ok(())
    }

    fn draw_chevron(
        &mut self,
        c: Point,
        size: f64,
        up: bool,
        col: [u8; 3],
    ) -> Result<()> {
        let dir = if up { -1.0 } else { 1.0 };
        let tip = Point::new(c.x, c.y + dir * size * 0.45);
        let left = Point::new(c.x - size, c.y - dir * size * 0.45);
        let right = Point::new(c.x + size, c.y - dir * size * 0.45);
        self.draw_navi_round_line(left, tip, 3.2, col)?;
        self.draw_navi_round_line(tip, right, 3.2, col)
    }

    fn draw_steering_wheel(
        &mut self,
        c: Point,
        r: f64,
        angle_deg: f64,
        glow: bool,
        col: [u8; 3],
    ) -> Result<()> {
        if glow {
            self.gfx
                .circle(c, r + 4.5, [14, 48, 28, 255])?;
        }
        self.gfx.ring(Ring {
            center: c,
            inner: r - 4.2,
            outer: r,
            start: 0.0,
            end: 360.0,
            segments: 40,
            color: [col[0], col[1], col[2], 255],
        })?;
        self.gfx.circle(c, 5.0, col)?;
        let rad = angle_deg.to_radians();
        for base_deg in [0.0_f64, 180.0, 90.0] {
            let a = rad + base_deg.to_radians();
            let end = Point::new(c.x + a.cos() * (r - 3.0), c.y + a.sin() * (r - 3.0));
            self.draw_navi_round_line(c, end, 3.6, col)?;
        }
        Ok(())
    }

    fn draw_battery_bolt_icon(&mut self, c: Point, frac: f64, col: [u8; 3]) -> Result<()> {
        self.gfx.ring(Ring {
            center: c,
            inner: 11.5,
            outer: 14.5,
            start: 0.0,
            end: 360.0,
            segments: 32,
            color: [44, 50, 62, 255],
        })?;
        let sweep = (frac.clamp(0.05, 1.0) * 360.0).max(20.0);
        self.gfx.ring(Ring {
            center: c,
            inner: 11.5,
            outer: 14.5,
            start: -90.0,
            end: -90.0 + sweep,
            segments: 32,
            color: [col[0], col[1], col[2], 255],
        })?;
        // Crisp mini bolt inside ring
        self.gfx.triangle(
            Point::new(c.x + 1.5, c.y - 7.5),
            Point::new(c.x - 4.5, c.y + 0.5),
            Point::new(c.x + 0.5, c.y + 0.5),
            WHITE,
        )?;
        self.gfx.triangle(
            Point::new(c.x - 1.5, c.y + 7.5),
            Point::new(c.x + 4.5, c.y - 0.5),
            Point::new(c.x - 0.5, c.y - 0.5),
            WHITE,
        )
    }

    fn draw_thermometer_icon(&mut self, c: Point) -> Result<()> {
        self.draw_navi_round_line(
            Point::new(c.x, c.y - 11.0),
            Point::new(c.x, c.y + 6.0),
            4.5,
            [176, 186, 200],
        )?;
        self.gfx.circle(Point::new(c.x, c.y + 8.0), 5.5, [176, 186, 200])?;
        self.gfx.circle(Point::new(c.x, c.y + 8.0), 2.8, SKY)
    }

    fn draw_clean_turn_arrow(
        &mut self,
        turn_type: i64,
        cx: f64,
        cy: f64,
        size: f64,
        col: [u8; 3],
    ) -> Result<()> {
        let w = (size * 0.14).max(3.2);
        let p = |dx: f64, dy: f64| Point::new(cx + dx * size, cy + dy * size);
        let is_left = [12, 16, 17, 75, 76, 102, 105, 112, 115, 118, 1002, 1006].contains(&turn_type);
        let is_right = [13, 19, 6, 43, 73, 74, 101, 104, 111, 114, 117, 123, 124, 1003, 1007]
            .contains(&turn_type);
        if turn_type == 14 {
            // U-turn (CCW winding)
            self.draw_navi_round_line(p(0.24, 0.42), p(0.24, -0.10), w, col)?;
            self.gfx.ring(Ring {
                center: p(0.0, -0.10),
                inner: size * 0.24 - w * 0.5,
                outer: size * 0.24 + w * 0.5,
                start: 180.0,
                end: 360.0,
                segments: 24,
                color: [col[0], col[1], col[2], 255],
            })?;
            self.draw_navi_round_line(p(-0.24, -0.10), p(-0.24, 0.20), w, col)?;
            return self.gfx.triangle(p(-0.24, 0.44), p(-0.04, 0.14), p(-0.44, 0.14), col);
        }
        if is_left {
            self.draw_navi_round_line(p(0.22, 0.44), p(0.22, -0.16), w, col)?;
            self.draw_navi_round_line(p(0.22, -0.16), p(-0.16, -0.16), w, col)?;
            return self
                .gfx
                .triangle(p(-0.46, -0.16), p(-0.12, 0.12), p(-0.12, -0.44), col);
        }
        if is_right {
            self.draw_navi_round_line(p(-0.22, 0.44), p(-0.22, -0.16), w, col)?;
            self.draw_navi_round_line(p(-0.22, -0.16), p(0.16, -0.16), w, col)?;
            return self
                .gfx
                .triangle(p(0.46, -0.16), p(0.12, -0.44), p(0.12, 0.12), col);
        }
        // Straight (CCW winding)
        self.draw_navi_round_line(p(0.0, 0.44), p(0.0, -0.16), w, col)?;
        self.gfx
            .triangle(p(0.0, -0.46), p(-0.26, -0.12), p(0.26, -0.12), col)
    }

    fn format_clock_hm(&self, unix_s: f64) -> String {
        let secs = unix_s.round() as i64;
        if let Some(off) = self.gear.utc_offset_seconds.and_then(FixedOffset::east_opt) {
            if let Some(dt) = Utc.timestamp_opt(secs, 0).single() {
                return dt.with_timezone(&off).format("%-H:%M").to_string();
            }
        }
        if let Some(dt) = chrono::Local.timestamp_opt(secs, 0).single() {
            return dt.format("%-H:%M").to_string();
        }
        "0:00".into()
    }
}

fn resolve_traffic_light(state: &ClusterUiState) -> (bool, bool, bool, bool) {
    if state.noo_light != 0 {
        return (
            state.noo_light == 1,
            state.noo_light == 3,
            state.noo_light == 2,
            state.noo_left_arrow,
        );
    }
    if let Some(tl) = state
        .navi_live
        .as_ref()
        .and_then(|n| n.traffic_light.as_ref())
    {
        let r = tl.red_on.unwrap_or(false);
        let g = tl.straight_on.unwrap_or(false);
        let l = tl.left_on.unwrap_or(false);
        if r || g || l {
            return (r, false, g, l);
        }
    }
    match state.traffic_state {
        1 => (true, false, false, false),
        2 => (false, false, true, false),
        3 => (false, true, false, false),
        _ => (false, false, false, false),
    }
}

fn resolve_speed_badge(state: &ClusterUiState, ko: bool) -> Option<(&'static str, [u8; 3])> {
    let sdi = state.navi_live.as_ref().and_then(|n| n.speed.as_ref());
    if let Some(s) = sdi {
        if s.section_active {
            return Some((if ko { "구간단속" } else { "SECTION" }, AMBER));
        }
        if let Some(kind) = s.sdi_type {
            return match kind {
                2 | 3 => Some((if ko { "구간" } else { "AVG" }, AMBER)),
                7 | 8 | 22 => Some((if ko { "어린이" } else { "SCHOOL" }, [242, 114, 48])),
                _ => Some((if ko { "카메라" } else { "CAM" }, AMBER)),
            };
        }
    }
    if state.speed_limit_source.as_deref() == Some("c") {
        return Some((if ko { "카메라" } else { "CAM" }, AMBER));
    }
    None
}

fn resolve_sdi_label(sdi: Option<&crate::models::NaviSpeedInfo>, ko: bool) -> &'static str {
    let Some(s) = sdi else {
        return if ko { "제한속도" } else { "SPEED LIMIT" };
    };
    if s.section_active {
        return if ko { "구간단속" } else { "SECTION CAM" };
    }
    match s.sdi_type.unwrap_or(-1) {
        1 => if ko { "신호과속" } else { "SIGNAL CAM" },
        2 | 3 => if ko { "구간단속" } else { "SECTION CAM" },
        4 => if ko { "이동식 단속" } else { "MOBILE CAM" },
        7 | 8 | 22 => if ko { "어린이보호" } else { "SCHOOL ZONE" },
        _ => if ko { "과속단속" } else { "SPEED CAM" },
    }
}

fn resolve_bottom_status_label(state: &ClusterUiState, ko: bool) -> &'static str {
    if state.worldview_active {
        return match state.worldview_intent {
            1 => if ko { "좌측 차로변경" } else { "Lane Left" },
            2 => if ko { "우측 차로변경" } else { "Lane Right" },
            3 => if ko { "자동 좌회전" } else { "Auto Left" },
            4 => if ko { "자동 우회전" } else { "Auto Right" },
            5 => if ko { "신호·정지 제어" } else { "Stop Control" },
            _ => if ko { "월드뷰 주행" } else { "WorldView" },
        };
    }
    if matches!(state.cruise_display_state, CruiseDisplayState::Engaged)
        || state.lfa_active.unwrap_or(false)
    {
        if ko { "자동주행" } else { "Autopilot" }
    } else if ko {
        "주행 대기"
    } else {
        "Standby"
    }
}

fn resolve_bottom_percent(state: &ClusterUiState) -> Option<f64> {
    if let Some(p) = state.engaged_prob.filter(|v| v.is_finite() && *v > 0.0) {
        return Some((p * 100.0).clamp(0.0, 100.0));
    }
    if let Some(r) = state.trip_report.as_ref() {
        if r.auto_ratio_percent.is_finite() && r.auto_ratio_percent > 0.0 {
            return Some(r.auto_ratio_percent.clamp(0.0, 100.0));
        }
    }
    state
        .fuel_gauge
        .filter(|v| v.is_finite())
        .map(|v| v.clamp(0.0, 100.0))
}

fn split_distance_parts(dist_m: i64, is_metric: bool) -> (String, &'static str) {
    let d = dist_m.max(0);
    if is_metric {
        if d >= 1000 {
            (format!("{:.1}", d as f64 / 1000.0), "km")
        } else {
            (format!("{d}"), "m")
        }
    } else {
        let ft = (d as f64) * display::METERS_TO_FEET;
        if ft >= 1000.0 {
            (format!("{:.1}", d as f64 / display::METERS_PER_MILE), "mi")
        } else {
            (format!("{:.0}", (ft / 10.0).round() * 10.0), "ft")
        }
    }
}

fn format_distance_compact(dist_m: i64, is_metric: bool) -> String {
    let (n, u) = split_distance_parts(dist_m, is_metric);
    format!("{n}{u}")
}

fn first_nonempty<'a>(items: &[&'a str]) -> &'a str {
    items
        .iter()
        .copied()
        .find(|s| !s.trim().is_empty())
        .unwrap_or("")
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::models::{NaviSpeedInfo, NaviTrafficLightInfo};

    #[test]
    fn traffic_light_prefers_noo_aux_then_navi_then_traffic_state() {
        let mut s = ClusterUiState::default();
        s.traffic_state = 2;
        assert_eq!(resolve_traffic_light(&s), (false, false, true, false));
        s.navi_live = Some(crate::models::NaviLiveState {
            traffic_light: Some(NaviTrafficLightInfo {
                red_on: Some(true),
                ..Default::default()
            }),
            ..Default::default()
        });
        assert_eq!(resolve_traffic_light(&s), (true, false, false, false));
        s.noo_light = 2;
        s.noo_left_arrow = true;
        assert_eq!(resolve_traffic_light(&s), (false, false, true, true));
    }

    #[test]
    fn sdi_labels_and_distances_format_cleanly() {
        let mut sdi = NaviSpeedInfo::default();
        sdi.sdi_type = Some(1);
        assert_eq!(resolve_sdi_label(Some(&sdi), true), "신호과속");
        sdi.section_active = true;
        assert_eq!(resolve_sdi_label(Some(&sdi), true), "구간단속");
        assert_eq!(format_distance_compact(280, true), "280m");
        assert_eq!(format_distance_compact(1500, true), "1.5km");
        assert_eq!(format_distance_compact(19900, true), "19.9km");
    }

    #[test]
    #[ignore = "renders Mode 8 Tesla WorldView preview frames to TESLA_HUD_PREVIEW_DIR"]
    fn render_tesla_mode8_preview_frames() {
        use crate::models::{
            DetectedVehicle, NaviGuidanceInfo, NaviLaneInfo, NaviLiveState, NaviRouteInfo,
            NaviSpeedInfo, NaviTrafficLightInfo,
        };
        use crate::renderer::{CaptureOptions, Options};
        use std::path::PathBuf;

        let out_dir = PathBuf::from(
            std::env::var("TESLA_HUD_PREVIEW_DIR").unwrap_or_else(|_| "/tmp".into()),
        );
        std::fs::create_dir_all(&out_dir).expect("create preview dir");
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../..");

        let mut opts = Options::default();
        opts.width = 1920;
        opts.height = 480;
        opts.screen_mode = crate::config::CLUSTER_SCREEN_MODE_TESLA_WORLDVIEW;
        opts.language = "ko".into();
        opts.is_metric = true;

        let mut renderer = ClusterUiRenderer::new(&root, opts);
        renderer.output_resources.hidden = true;

        // Scene 1: Reference-matched intersection stop (Ioniq 5 PE, 0 km/h, set 80, limit 60, camera 280m)
        let mut s1 = ClusterUiState::default();
        s1.onroad = true;
        s1.car_fingerprint = "HYUNDAI_IONIQ_5_PE".into();
        s1.gear_text = Some("D".into());
        s1.speed_kph = 0.0;
        s1.display_speed_kph = Some(0.0);
        s1.cruise_kph = Some(80);
        s1.cruise_display_state = CruiseDisplayState::Engaged;
        s1.lfa_active = Some(true);
        s1.accel_mps2 = 0.05;
        s1.brake = 0.4;
        s1.steering_angle_deg = Some(-6.0);
        s1.cruise_gap = Some(3);
        s1.speed_limit_kph = Some(60);
        s1.fuel_gauge = Some(18.0);
        s1.engaged_prob = Some(0.87);
        s1.lane_width_m = 3.5;
        s1.traffic_state = 1;
        s1.noo_light = 1;
        s1.noo_stop_line_m = Some(14.5);
        s1.noo_crosswalk_m = Some(16.5);
        s1.noo_left_line = 3; // double yellow
        s1.noo_right_line = 2; // dashed white
        s1.worldview_connected = true;
        s1.worldview_active = true;
        s1.worldview_align = 0; // MAP LOCKED
        s1.worldview_intent = 0; // KEEP (자동주행 / 월드뷰 주행)
        s1.cpu_temp_c = Some(12.0); // Show 12° in preview top-right strip
        s1.worldview_n_lanes = 5;
        s1.worldview_n_agents = 4;
        s1.worldview_infer_ms = 6.2;
        s1.detected_vehicles = vec![
            DetectedVehicle {
                label: "lead".into(),
                longitudinal_m: 26.0,
                lateral_m: -0.1,
                primary: true,
                probability: 0.96,
                ..Default::default()
            },
            DetectedVehicle {
                label: "truck".into(),
                longitudinal_m: 34.0,
                lateral_m: -3.4,
                probability: 0.92,
                ..Default::default()
            },
            DetectedVehicle {
                label: "motorcycle".into(),
                longitudinal_m: 23.0,
                lateral_m: 3.1,
                probability: 0.9,
                ..Default::default()
            },
            DetectedVehicle {
                label: "pedestrian".into(),
                longitudinal_m: 17.5,
                lateral_m: -4.2,
                probability: 0.88,
                ..Default::default()
            },
            DetectedVehicle {
                label: "car".into(),
                longitudinal_m: 44.0,
                lateral_m: 3.3,
                probability: 0.85,
                ..Default::default()
            },
        ];
        s1.navi_live = Some(NaviLiveState {
            current: Some(NaviGuidanceInfo {
                distance_m: 350,
                turn_type: 12, // left turn
                road_name: "강변북로 구리 방면".into(),
                main_text: "강변북로 구리 방면".into(),
                ..Default::default()
            }),
            next: Some(NaviGuidanceInfo {
                distance_m: 800,
                turn_type: 13, // right turn
                ..Default::default()
            }),
            lane_current: Some(NaviLaneInfo {
                count: 5,
                visible: true,
                current_lane: 2,
                turn_info: vec![1, 3, 2, 2, 4],
                available: vec![1, 3, 0, 0, 0],
                ..Default::default()
            }),
            speed: Some(NaviSpeedInfo {
                road_limit_kph: Some(60),
                sdi_type: Some(0),
                sdi_distance_m: Some(280),
                sdi_speed_limit_kph: Some(60),
                ..Default::default()
            }),
            traffic_light: Some(NaviTrafficLightInfo {
                red_on: Some(true),
                ..Default::default()
            }),
            route: Some(NaviRouteInfo {
                remaining_distance_m: 19900,
                remaining_time_s: 1800,
                ..Default::default()
            }),
            ..Default::default()
        });

        let clock = FrameClock {
            monotonic: 10.0,
            perf_counter: 10.0,
            wall_time: 1_767_221_280.0,
        };
        let f1 = renderer
            .capture_state_at(&s1, clock, CaptureOptions::default())
            .expect("capture s1");
        std::fs::write(out_dir.join("mode8_stopped.rgba"), &f1.rgba).expect("write s1");

        // Scene 2: Highway cruising 88 km/h with gentle curve & lane change left
        let mut s2 = s1.clone();
        s2.speed_kph = 88.0;
        s2.display_speed_kph = Some(88.0);
        s2.cruise_kph = Some(100);
        s2.speed_limit_kph = Some(100);
        s2.brake = 0.0;
        s2.accel_mps2 = 0.45;
        s2.left_signal = true;
        s2.steering_angle_deg = Some(-14.0);
        s2.planned_curvature_m_inv = Some(0.0045);
        s2.noo_light = 2;
        s2.noo_left_arrow = true;
        s2.noo_stop_line_m = None;
        s2.noo_crosswalk_m = None;
        s2.worldview_intent = 2; // lane change left
        s2.fuel_gauge = Some(72.0);
        if let Some(ref mut nav) = s2.navi_live {
            nav.speed = Some(NaviSpeedInfo {
                road_limit_kph: Some(100),
                sdi_type: Some(2),
                sdi_distance_m: Some(650),
                sdi_speed_limit_kph: Some(100),
                section_active: true,
                ..Default::default()
            });
            nav.traffic_light = None;
        }
        let f2 = renderer
            .capture_state_at(&s2, clock, CaptureOptions::default())
            .expect("capture s2");
        std::fs::write(out_dir.join("mode8_cruising.rgba"), &f2.rgba).expect("write s2");
    }
}
