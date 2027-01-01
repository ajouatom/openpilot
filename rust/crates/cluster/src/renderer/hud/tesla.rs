//! Mode 8 (`CLUSTER_SCREEN_MODE_TESLA_WORLDVIEW`): original Tesla FSD-inspired
//! 2D HUD overlay on the `1920 x 480` wide cluster canvas.
//!
//! Layout philosophy (authentic Tesla Model S/3 FSD instrument cluster):
//! - Left floating rail: PRND gear strip + crisp speed limit plate, large speed
//!   numeral + bidirectional EV Power/Regen bar, Tesla-blue Autosteer wheel +
//!   `MAX` set-speed capsule + gap bars, horizontal EV battery capsule + live
//!   `WorldView` status pill.
//! - Center: unobstructed full-height 3D studio `WorldView` road (no bottom bar
//!   cutting across the ego car; traffic light lives in 3D over the stop line).
//! - Right floating glass navigation card: minimalist top status (temp · clock),
//!   unified dark-glass Tesla Nav card (primary TBT + road name + integrated
//!   lane-guidance bar + next turn + ETA/distance footer), plus dynamic speed
//!   camera / `WorldView` decision alert chip when active.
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

const WHITE: [u8; 3] = [244, 248, 255];
const SILVER: [u8; 3] = [204, 214, 228];
const MUTED: [u8; 3] = [138, 149, 168];
const DIM: [u8; 3] = [82, 92, 110];
const TESLA_BLUE: [u8; 3] = [56, 142, 255];
const TESLA_CYAN: [u8; 3] = [96, 188, 255];
const REGEN_GREEN: [u8; 3] = [48, 214, 118];
const AMBER: [u8; 3] = [255, 168, 38];
const CORAL: [u8; 3] = [245, 68, 62];
const GLASS_BG: [u8; 4] = [18, 22, 31, 255];
const GLASS_INNER: [u8; 4] = [26, 32, 44, 255];
const GLASS_BORDER: [u8; 4] = [46, 56, 74, 255];

impl ClusterUiRenderer {
    /// Draws the complete original Tesla FSD-style Mode 8 `WorldView` HUD overlay.
    pub(crate) fn draw_tesla_worldview_hud(
        &mut self,
        state: &ClusterUiState,
        clock: FrameClock,
    ) -> Result<()> {
        self.draw_tesla_left_driving_rail(state)?;
        self.draw_tesla_top_center_alert(state)?;
        self.draw_tesla_right_status_bar(state, clock.wall_time)?;
        self.draw_tesla_right_nav_card(state, clock.wall_time)?;
        Ok(())
    }

    /// Left Tesla cluster column: PRND + Limit plate, Speed + Power/Regen bar,
    /// Autosteer + MAX capsule + gap ticks, Battery capsule + WorldView mode pill.
    fn draw_tesla_left_driving_rail(&mut self, state: &ClusterUiState) -> Result<()> {
        let ko = self.language == "ko";
        let x0 = 26.0;
        let rail_w = 356.0;
        let right_x = x0 + rail_w;

        // 1) Top Row: Tesla PRND Gear Strip (left) + Speed Limit Plate (right)
        let active_gear = state
            .gear_text
            .as_deref()
            .map(str::trim)
            .filter(|g| !g.is_empty())
            .unwrap_or("D");
        let gears = ["P", "R", "N", "D"];
        for (i, g) in gears.iter().enumerate() {
            let gx = x0 + 12.0 + (i as f64) * 34.0;
            let is_active = active_gear.eq_ignore_ascii_case(g);
            let col = if is_active { WHITE } else { DIM };
            self.draw_text(g, gx, 34.0, if is_active { 26.0 } else { 22.0 }, col, Anchor::Center)?;
            if is_active {
                self.rounded_rect(
                    Rect::new(gx - 9.0, 50.0, 18.0, 3.0),
                    1.5,
                    [TESLA_BLUE[0], TESLA_BLUE[1], TESLA_BLUE[2], 255],
                    None,
                    0.0,
                )?;
            }
        }

        // Crisp Tesla Speed Limit Sign Plate (top-right of left rail)
        let sdi = state.navi_live.as_ref().and_then(|n| n.speed.as_ref());
        let limit = sdi
            .and_then(|s| s.sdi_speed_limit_kph.or(s.road_limit_kph))
            .or(state.speed_limit_kph)
            .filter(|&v| v > 0);
        if let Some(lim_v) = limit {
            let lim_disp = display::display_speed(lim_v as f64, self.is_metric).round();
            let lim_txt = format!("{lim_disp:.0}");
            let plate_w = 72.0;
            let plate_h = 66.0;
            let px = right_x - plate_w;
            let py = 16.0;
            let over = state.speed_kph > (lim_v as f64) + 4.0;
            let border = if over {
                [CORAL[0], CORAL[1], CORAL[2], 255]
            } else {
                [198, 206, 218, 255]
            };
            self.rounded_rect(
                Rect::new(px, py, plate_w, plate_h),
                10.0,
                [244, 247, 252, 255],
                Some(border),
                if over { 3.0 } else { 2.0 },
            )?;
            self.draw_text(
                "LIMIT",
                px + plate_w * 0.5,
                py + 15.0,
                11.0,
                [76, 84, 98],
                Anchor::Center,
            )?;
            self.draw_text(
                &lim_txt,
                px + plate_w * 0.5,
                py + 44.0,
                if lim_txt.len() >= 3 { 30.0 } else { 36.0 },
                [14, 18, 26],
                Anchor::Center,
            )?;
        }

        // 2) Giant Tesla Speed Numeral + Unit
        let speed_raw = state.display_speed_kph.unwrap_or(state.speed_kph);
        let speed_disp = display::display_speed(speed_raw, self.is_metric)
            .round()
            .max(0.0);
        let speed_str = format!("{speed_disp:.0}");
        self.draw_text(&speed_str, x0 + 6.0, 146.0, 132.0, WHITE, Anchor::Left)?;
        self.draw_text(
            display::speed_unit(self.is_metric),
            x0 + 10.0,
            218.0,
            20.0,
            MUTED,
            Anchor::Left,
        )?;

        // Right of speed numeral: Tesla Autosteer Blue Wheel + MAX Cruise Capsule
        let engaged = matches!(state.cruise_display_state, CruiseDisplayState::Engaged);
        let lat_on = state.lfa_active.unwrap_or(engaged);
        let wheel_center = Point::new(right_x - 36.0, 128.0);
        self.draw_tesla_autosteer_wheel(
            wheel_center,
            26.0,
            -state.steering_angle_deg.unwrap_or(0.0),
            lat_on,
        )?;

        // MAX Set-Speed Capsule directly below Autosteer wheel
        let cap_w = 88.0;
        let cap_h = 56.0;
        let cap_x = right_x - cap_w;
        let cap_y = 172.0;
        let cap_border = if engaged {
            [TESLA_BLUE[0], TESLA_BLUE[1], TESLA_BLUE[2], 255]
        } else {
            GLASS_BORDER
        };
        self.rounded_rect(
            Rect::new(cap_x, cap_y, cap_w, cap_h),
            12.0,
            GLASS_BG,
            Some(cap_border),
            if engaged { 2.0 } else { 1.2 },
        )?;
        self.draw_text(
            "MAX",
            cap_x + cap_w * 0.5,
            cap_y + 14.0,
            12.0,
            if engaged { TESLA_CYAN } else { DIM },
            Anchor::Center,
        )?;
        let cruise_str = state.cruise_kph.filter(|&v| v > 0).map_or_else(
            || "--".into(),
            |v| {
                format!(
                    "{:.0}",
                    display::display_speed(v as f64, self.is_metric).round()
                )
            },
        );
        self.draw_text(
            &cruise_str,
            cap_x + cap_w * 0.5,
            cap_y + 39.0,
            28.0,
            if engaged { WHITE } else { MUTED },
            Anchor::Center,
        )?;

        // 3) Authentic Tesla Bidirectional EV Power / Regen Bar (y = 252)
        let pr_y = 252.0;
        let pr_h = 7.0;
        let mid_x = x0 + rail_w * 0.5;
        self.rounded_rect(
            Rect::new(x0, pr_y, rail_w, pr_h),
            3.5,
            [28, 34, 46, 255],
            None,
            0.0,
        )?;
        // Normalized accel: positive = power right (white/blue), negative = regen left (emerald)
        let accel = if state.brake > 0.05 {
            -(state.brake * 2.4).max(-state.accel_mps2)
        } else {
            state.accel_mps2
        };
        let frac = (accel / 3.0).clamp(-1.0, 1.0);
        if frac > 0.02 {
            let w = (rail_w * 0.5 * frac).max(6.0);
            self.rounded_rect(
                Rect::new(mid_x, pr_y, w, pr_h),
                3.5,
                [TESLA_CYAN[0], TESLA_CYAN[1], TESLA_CYAN[2], 255],
                None,
                0.0,
            )?;
        } else if frac < -0.02 {
            let w = (rail_w * 0.5 * (-frac)).max(6.0);
            self.rounded_rect(
                Rect::new(mid_x - w, pr_y, w, pr_h),
                3.5,
                [REGEN_GREEN[0], REGEN_GREEN[1], REGEN_GREEN[2], 255],
                None,
                0.0,
            )?;
        }
        // Center zero notch
        self.rounded_rect(
            Rect::new(mid_x - 1.5, pr_y - 3.0, 3.0, pr_h + 6.0),
            1.5,
            [188, 198, 214, 255],
            None,
            0.0,
        )?;
        self.draw_text(
            if ko { "회생" } else { "REGEN" },
            x0,
            pr_y + 20.0,
            13.0,
            DIM,
            Anchor::Left,
        )?;
        self.draw_text(
            if ko { "출력" } else { "POWER" },
            right_x,
            pr_y + 20.0,
            13.0,
            DIM,
            Anchor::Right,
        )?;

        // 4) Compact WorldView-NOO Status + Follow Distance Card (y = 296..388)
        let card_y = 296.0;
        let card_h = 92.0;
        let wv_accent = if state.worldview_active {
            match state.worldview_intent {
                1 | 2 => TESLA_CYAN,
                5 => AMBER,
                _ => TESLA_BLUE,
            }
        } else if engaged {
            TESLA_BLUE
        } else {
            DIM
        };
        self.rounded_rect(
            Rect::new(x0, card_y, rail_w, card_h),
            14.0,
            GLASS_BG,
            Some(if state.worldview_active {
                [wv_accent[0], wv_accent[1], wv_accent[2], 255]
            } else {
                GLASS_BORDER
            }),
            1.2,
        )?;
        // Row 1 inside card: Status dot + WorldView / FSD mode + align tag
        self.gfx
            .circle(Point::new(x0 + 20.0, card_y + 26.0), 5.5, wv_accent)?;
        let mode_lbl = resolve_worldview_mode_label(state, ko);
        self.draw_text(mode_lbl, x0 + 36.0, card_y + 26.0, 22.0, WHITE, Anchor::Left)?;
        if state.worldview_connected {
            let align = match state.worldview_align {
                0 => "MAP",
                1 => "COARSE",
                _ => "VISION",
            };
            self.rounded_rect(
                Rect::new(right_x - 84.0, card_y + 13.0, 70.0, 26.0),
                6.0,
                GLASS_INNER,
                None,
                0.0,
            )?;
            self.draw_text(
                align,
                right_x - 49.0,
                card_y + 26.0,
                14.0,
                TESLA_CYAN,
                Anchor::Center,
            )?;
        }

        // Row 2 inside card: Follow gap ticks (left) + Lead distance or Auto% (right)
        let gap = state.cruise_gap.unwrap_or(3).clamp(1, 4);
        self.draw_text(
            if ko { "차간" } else { "GAP" },
            x0 + 18.0,
            card_y + 66.0,
            15.0,
            MUTED,
            Anchor::Left,
        )?;
        for i in 0..4 {
            let gx = x0 + 62.0 + (i as f64) * 28.0;
            let active = (i + 1) <= gap;
            self.rounded_rect(
                Rect::new(gx, card_y + 60.0, 22.0, 10.0),
                4.0,
                if active {
                    [TESLA_BLUE[0], TESLA_BLUE[1], TESLA_BLUE[2], 255]
                } else {
                    [36, 44, 58, 255]
                },
                None,
                0.0,
            )?;
        }
        if let Some(lead) = state.detected_vehicles.iter().find(|v| v.primary) {
            let d = format_distance_compact(lead.longitudinal_m.round() as i64, self.is_metric);
            let txt = if ko {
                format!("선행 {d}")
            } else {
                format!("Lead {d}")
            };
            self.draw_text(&txt, right_x - 16.0, card_y + 66.0, 18.0, SILVER, Anchor::Right)?;
        } else if let Some(pct) = resolve_auto_percent(state) {
            let txt = format!("{pct:.0}%");
            self.draw_text(&txt, right_x - 16.0, card_y + 66.0, 18.0, SILVER, Anchor::Right)?;
        }

        // 5) Bottom-Left: Authentic Tesla Horizontal EV Battery Capsule + Signal Text
        let bot_y = 436.0;
        if let Some(soc) = state.fuel_gauge.filter(|v| v.is_finite()) {
            let pct = soc.round().clamp(0.0, 100.0);
            self.draw_tesla_battery_capsule(Point::new(x0, bot_y - 12.0), pct / 100.0)?;
            let soc_txt = format!("{pct:.0}%");
            self.draw_text(&soc_txt, x0 + 58.0, bot_y, 24.0, WHITE, Anchor::Left)?;
        }
        // Subtle live traffic-light or flash-state tag at bottom-right of left rail
        let sig_txt = resolve_signal_note(state, ko);
        if !sig_txt.is_empty() {
            let sig_col = if state.noo_light == 1 || state.traffic_state == 1 {
                CORAL
            } else if state.noo_light == 2 || state.traffic_state == 2 {
                REGEN_GREEN
            } else {
                AMBER
            };
            self.draw_text(sig_txt, right_x, bot_y, 19.0, sig_col, Anchor::Right)?;
        }
        Ok(())
    }

    /// Top-center sleek Tesla dynamic alert pill: shows ONLY when a speed camera,
    /// red-light stop, or active WorldView lane-change/turn maneuver is occurring.
    fn draw_tesla_top_center_alert(&mut self, state: &ClusterUiState) -> Result<()> {
        let ko = self.language == "ko";
        let sdi = state.navi_live.as_ref().and_then(|n| n.speed.as_ref());
        let cam_dist = sdi
            .and_then(|s| s.sdi_distance_m)
            .filter(|&d| d > 0)
            .or_else(|| {
                sdi.filter(|s| s.section_active)
                    .and_then(|s| s.section_remaining_distance_m)
                    .map(|d| d.round() as i64)
                    .filter(|&d| d > 0)
            });
        let cam_lim = sdi
            .and_then(|s| s.sdi_speed_limit_kph)
            .filter(|&v| v > 0)
            .or_else(|| {
                sdi.filter(|s| s.section_active)
                    .and_then(|s| s.section_speed_limit_kph)
                    .filter(|&v| v > 0)
            });

        let banner = if state.worldview_active && state.worldview_intent > 0 {
            let txt = match state.worldview_intent {
                1 => if ko { "좌측 차로변경 진행" } else { "Changing Lane Left" },
                2 => if ko { "우측 차로변경 진행" } else { "Changing Lane Right" },
                3 => if ko { "교차로 좌회전 진행" } else { "Turning Left" },
                4 => if ko { "교차로 우회전 진행" } else { "Turning Right" },
                _ => if ko { "정지선 감속 · 양보" } else { "Stopping for Control" },
            };
            Some((txt.to_owned(), TESLA_BLUE))
        } else if let Some(dist_m) = cam_dist {
            let label = resolve_sdi_label(sdi, ko);
            let dist = format_distance_compact(dist_m, self.is_metric);
            let msg = if let Some(lv) = cam_lim {
                let d_lim = display::display_speed(lv as f64, self.is_metric).round();
                format!("{label} {d_lim:.0}  ·  {dist}")
            } else {
                format!("{label}  ·  {dist}")
            };
            Some((msg, CORAL))
        } else {
            None
        };

        let Some((text, accent)) = banner else {
            return Ok(());
        };
        let (tw, _) = self.measure_text(&text, 22.0, None)?;
        let pw = (tw + 60.0).clamp(240.0, 520.0);
        let ph = 42.0;
        let px = 940.0 - pw * 0.5;
        let py = 14.0;
        self.rounded_rect(
            Rect::new(px, py, pw, ph),
            21.0,
            GLASS_BG,
            Some([accent[0], accent[1], accent[2], 255]),
            1.4,
        )?;
        self.gfx.circle(Point::new(px + 22.0, py + ph * 0.5), 6.0, accent)?;
        self.draw_text(&text, px + 38.0, py + ph * 0.5, 21.0, WHITE, Anchor::Left)
    }

    /// Minimalist top-right status strip (Temperature · Clock).
    fn draw_tesla_right_status_bar(
        &mut self,
        state: &ClusterUiState,
        wall_time: f64,
    ) -> Result<()> {
        let cy = 32.0;
        let clock_str = state
            .center_clock_text
            .as_deref()
            .map(str::trim)
            .filter(|t| !t.is_empty())
            .map_or_else(
                || self.format_clock_hm(wall_time),
                |t| {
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

        let mut rx = 1894.0;
        let (cw, _) = self.measure_text(&clock_str, 26.0, None)?;
        self.draw_text(&clock_str, rx, cy, 26.0, WHITE, Anchor::Right)?;
        rx -= cw + 20.0;

        let temp_opt = weather::snapshot(state.weather_position)
            .map(|w| w.temp)
            .or(state.cpu_temp_c);
        if let Some(temp_c) = temp_opt {
            self.gfx.circle(Point::new(rx + 6.0, cy), 2.5, DIM)?;
            rx -= 14.0;
            self.gfx.ring(Ring {
                center: Point::new(rx - 3.0, cy - 8.0),
                inner: 2.0,
                outer: 3.6,
                start: 0.0,
                end: 360.0,
                segments: 16,
                color: [SILVER[0], SILVER[1], SILVER[2], 255],
            })?;
            rx -= 10.0;
            let t_str = format!("{:.0}", temp_c.round());
            self.draw_text(&t_str, rx, cy, 25.0, SILVER, Anchor::Right)?;
        }
        Ok(())
    }

    /// Unified Tesla Dark-Glass Navigation Card on the right (keeps the 3D road
    /// center & bottom 100% open and uncluttered):
    /// Primary TBT + road name -> Integrated lane arrows -> Next turn -> ETA footer.
    fn draw_tesla_right_nav_card(
        &mut self,
        state: &ClusterUiState,
        wall_time: f64,
    ) -> Result<()> {
        let ko = self.language == "ko";
        let card_x = 1488.0;
        let card_y = 62.0;
        let card_w = 406.0;
        let card_h = 396.0;

        let current = state.navi_live.as_ref().and_then(|n| n.current.as_ref());
        let next = state.navi_live.as_ref().and_then(|n| n.next.as_ref());
        let lane = state
            .navi_live
            .as_ref()
            .and_then(|n| n.lane_current.as_ref().or_else(|| n.lane_ahead.first()));
        let route = state
            .navi_live
            .as_ref()
            .and_then(|n| n.route.as_ref())
            .filter(|r| r.remaining_distance_m > 0 || r.remaining_time_s > 0);

        if current.is_none() && lane.is_none() && route.is_none() {
            // Compact WorldView telemetry card when driving without active navigation route.
            let h = 152.0;
            self.rounded_rect(
                Rect::new(card_x, card_y, card_w, h),
                18.0,
                GLASS_BG,
                Some(GLASS_BORDER),
                1.2,
            )?;
            self.draw_text(
                if ko { "월드뷰 주행 정보" } else { "WorldView Telemetry" },
                card_x + 22.0,
                card_y + 32.0,
                20.0,
                MUTED,
                Anchor::Left,
            )?;
            let agents = state
                .worldview_n_agents
                .max(u8::try_from(state.detected_vehicles.len()).unwrap_or(0));
            let line1 = if ko {
                format!("인식 객체 {agents}대 · 차로 {}개", state.worldview_n_lanes.max(3))
            } else {
                format!("{agents} Objects · {} Lanes", state.worldview_n_lanes.max(3))
            };
            self.draw_text(&line1, card_x + 22.0, card_y + 78.0, 24.0, WHITE, Anchor::Left)?;
            let ms_line = if state.worldview_infer_ms > 0.5 {
                format!("NPU {:.1} ms", state.worldview_infer_ms)
            } else if ko {
                "경로 안내 대기 중".into()
            } else {
                "No Active Route".into()
            };
            self.draw_text(&ms_line, card_x + 22.0, card_y + 118.0, 19.0, TESLA_CYAN, Anchor::Left)?;
            return Ok(());
        }

        // Main unified Tesla Nav Card shell
        self.rounded_rect(
            Rect::new(card_x, card_y, card_w, card_h),
            18.0,
            GLASS_BG,
            Some(GLASS_BORDER),
            1.2,
        )?;

        // Section 1: Primary Turn-by-Turn (y = card_y + 14..132)
        if let Some(cur) = current {
            self.draw_clean_turn_arrow(cur.turn_type, card_x + 54.0, card_y + 68.0, 56.0, WHITE)?;
            let (dist_num, dist_unit) = split_distance_parts(cur.distance_m, self.is_metric);
            self.draw_text(&dist_num, card_x + 108.0, card_y + 54.0, 52.0, WHITE, Anchor::Left)?;
            let (dw, _) = self.measure_text(&dist_num, 52.0, None)?;
            self.draw_text(
                dist_unit,
                card_x + 108.0 + dw + 5.0,
                card_y + 64.0,
                25.0,
                MUTED,
                Anchor::Left,
            )?;
            let dir_text = first_nonempty(&[
                cur.near_direction.as_str(),
                cur.road_name.as_str(),
                cur.main_text.as_str(),
            ]);
            if !dir_text.is_empty() {
                let clipped = self.ellipsize_text(dir_text, 23.0, card_w - 126.0)?;
                self.draw_text(&clipped, card_x + 108.0, card_y + 102.0, 23.0, SILVER, Anchor::Left)?;
            }
        }

        // Hairline divider 1
        self.gfx.line(
            Point::new(card_x + 20.0, card_y + 142.0),
            Point::new(card_x + card_w - 20.0, card_y + 142.0),
            1.0,
            [38, 46, 62, 255],
        )?;

        // Section 2: Integrated Tesla Lane Guidance Strip (y = card_y + 156..238)
        if let Some(l) = lane {
            let count = l
                .count
                .max(i64::try_from(l.available.len()).unwrap_or(0))
                .max(i64::try_from(l.turn_info.len()).unwrap_or(0))
                .clamp(0, 7);
            if count > 0 {
                let cell_w = ((card_w - 48.0) / (count as f64)).min(58.0);
                let cell_h = 56.0;
                let total_w = (count as f64) * cell_w;
                let lx0 = card_x + (card_w - total_w) * 0.5;
                let ly0 = card_y + 158.0;
                let cur_idx = if (1..=count).contains(&l.current_lane) {
                    l.current_lane - 1
                } else {
                    -1
                };
                for idx in 0..count {
                    let i = usize::try_from(idx).unwrap_or(0);
                    let recommended = l.available.get(i).is_some_and(|&v| v > 0);
                    let code = l.turn_info.get(i).copied().unwrap_or(2);
                    let x = lx0 + (idx as f64) * cell_w;
                    if recommended {
                        self.rounded_rect(
                            Rect::new(x + 3.0, ly0, cell_w - 6.0, cell_h),
                            9.0,
                            GLASS_INNER,
                            Some([TESLA_BLUE[0], TESLA_BLUE[1], TESLA_BLUE[2], 255]),
                            1.4,
                        )?;
                    }
                    self.draw_lane_pill_arrow(
                        x + cell_w * 0.5,
                        ly0 + cell_h * 0.5,
                        code,
                        if recommended { WHITE } else { DIM },
                    )?;
                    if idx == cur_idx {
                        self.rounded_rect(
                            Rect::new(x + 12.0, ly0 + cell_h + 6.0, cell_w - 24.0, 3.5),
                            2.0,
                            [TESLA_CYAN[0], TESLA_CYAN[1], TESLA_CYAN[2], 255],
                            None,
                            0.0,
                        )?;
                    }
                }
            }
        }

        // Section 3: Next Turn Sub-Strip (y = card_y + 244..304)
        let next_y = card_y + 248.0;
        self.rounded_rect(
            Rect::new(card_x + 16.0, next_y, card_w - 32.0, 52.0),
            11.0,
            GLASS_INNER,
            None,
            0.0,
        )?;
        if let Some(nxt) = next.filter(|n| n.distance_m > 0) {
            self.draw_text(
                if ko { "다음" } else { "THEN" },
                card_x + 32.0,
                next_y + 26.0,
                17.0,
                MUTED,
                Anchor::Left,
            )?;
            self.draw_clean_turn_arrow(nxt.turn_type, card_x + 106.0, next_y + 26.0, 26.0, WHITE)?;
            let next_dist = format_distance_compact(nxt.distance_m, self.is_metric);
            self.draw_text(
                &next_dist,
                card_x + 136.0,
                next_y + 26.0,
                22.0,
                WHITE,
                Anchor::Left,
            )?;
        } else {
            self.draw_text(
                if ko { "경로 안내 중" } else { "Following Route" },
                card_x + 32.0,
                next_y + 26.0,
                18.0,
                MUTED,
                Anchor::Left,
            )?;
        }

        // Section 4: Integrated Trip ETA / Remaining Distance Footer (y = card_y + 314..388)
        if let Some(r) = route {
            let eta_s = wall_time + (r.remaining_time_s.max(0) as f64);
            let eta_clock = self.format_clock_hm(eta_s);
            let mins = ((r.remaining_time_s as f64) / 60.0).round().max(1.0) as i64;
            let dur = if mins >= 60 {
                if ko {
                    format!("{}시간 {}분", mins / 60, mins % 60)
                } else {
                    format!("{}h {}m", mins / 60, mins % 60)
                }
            } else if ko {
                format!("{mins}분")
            } else {
                format!("{mins} min")
            };
            let dist = format_distance_compact(r.remaining_distance_m, self.is_metric);

            let foot_y = card_y + 340.0;
            self.draw_text(&dur, card_x + 22.0, foot_y, 26.0, WHITE, Anchor::Left)?;
            self.draw_text(&dist, card_x + card_w - 22.0, foot_y, 24.0, SILVER, Anchor::Right)?;

            let sub = if ko {
                format!("{eta_clock} 도착 예정")
            } else {
                format!("Arrival {eta_clock}")
            };
            self.draw_text(&sub, card_x + 22.0, card_y + 372.0, 17.0, MUTED, Anchor::Left)?;
        }
        Ok(())
    }

    fn draw_tesla_autosteer_wheel(
        &mut self,
        c: Point,
        r: f64,
        angle_deg: f64,
        active: bool,
    ) -> Result<()> {
        if active {
            // Iconic solid Tesla-blue circular Autosteer badge with white steering icon
            self.gfx
                .circle(c, r + 4.0, [20, 44, 82, 255])?;
            self.gfx.circle(c, r, TESLA_BLUE)?;
        } else {
            self.gfx.circle(c, r, [28, 34, 46, 255])?;
        }
        let fg = if active { WHITE } else { MUTED };
        let inner_r = r * 0.64;
        self.gfx.ring(Ring {
            center: c,
            inner: inner_r - 3.2,
            outer: inner_r,
            start: 0.0,
            end: 360.0,
            segments: 36,
            color: [fg[0], fg[1], fg[2], 255],
        })?;
        self.gfx.circle(c, 3.8, fg)?;
        let rad = angle_deg.to_radians();
        for base_deg in [0.0_f64, 180.0, 90.0] {
            let a = rad + base_deg.to_radians();
            let end = Point::new(c.x + a.cos() * (inner_r - 2.0), c.y + a.sin() * (inner_r - 2.0));
            self.draw_navi_round_line(c, end, 3.0, fg)?;
        }
        Ok(())
    }

    fn draw_tesla_battery_capsule(&mut self, origin: Point, frac: f64) -> Result<()> {
        let w = 44.0;
        let h = 22.0;
        // Outer outline
        self.rounded_rect(
            Rect::new(origin.x, origin.y, w, h),
            5.0,
            [18, 22, 30, 255],
            Some([148, 158, 174, 255]),
            1.6,
        )?;
        // Positive battery terminal nub on right
        self.rounded_rect(
            Rect::new(origin.x + w + 1.0, origin.y + 6.0, 4.0, 10.0),
            1.5,
            [148, 158, 174, 255],
            None,
            0.0,
        )?;
        let fill_col = if frac < 0.20 {
            AMBER
        } else {
            REGEN_GREEN
        };
        let fill_w = ((w - 6.0) * frac.clamp(0.06, 1.0)).max(4.0);
        self.rounded_rect(
            Rect::new(origin.x + 3.0, origin.y + 3.0, fill_w, h - 6.0),
            3.0,
            [fill_col[0], fill_col[1], fill_col[2], 255],
            None,
            0.0,
        )
    }

    fn draw_lane_pill_arrow(&mut self, cx: f64, cy: f64, code: i64, col: [u8; 3]) -> Result<()> {
        let (has_left, has_straight, has_right) = decode_lane_turn_bits(code);
        let w = 3.6;
        let shaft_x = if has_left && !has_straight && !has_right {
            cx + 4.0
        } else if has_right && !has_straight && !has_left {
            cx - 4.0
        } else {
            cx
        };
        self.draw_navi_round_line(
            Point::new(shaft_x, cy + 16.0),
            Point::new(shaft_x, if has_straight { cy - 9.0 } else { cy - 3.0 }),
            w,
            col,
        )?;
        if has_straight {
            self.gfx.triangle(
                Point::new(shaft_x, cy - 18.0),
                Point::new(shaft_x - 7.5, cy - 7.5),
                Point::new(shaft_x + 7.5, cy - 7.5),
                col,
            )?;
        }
        if has_left {
            let by = if has_straight { cy - 1.0 } else { cy - 3.0 };
            self.draw_navi_round_line(
                Point::new(shaft_x, by),
                Point::new(shaft_x - 9.0, by),
                w,
                col,
            )?;
            self.gfx.triangle(
                Point::new(shaft_x - 16.5, by),
                Point::new(shaft_x - 7.5, by + 6.5),
                Point::new(shaft_x - 7.5, by - 6.5),
                col,
            )?;
        }
        if has_right {
            let by = if has_straight { cy - 1.0 } else { cy - 3.0 };
            self.draw_navi_round_line(
                Point::new(shaft_x, by),
                Point::new(shaft_x + 9.0, by),
                w,
                col,
            )?;
            self.gfx.triangle(
                Point::new(shaft_x + 16.5, by),
                Point::new(shaft_x + 7.5, by - 6.5),
                Point::new(shaft_x + 7.5, by + 6.5),
                col,
            )?;
        }
        Ok(())
    }

    fn draw_clean_turn_arrow(
        &mut self,
        turn_type: i64,
        cx: f64,
        cy: f64,
        size: f64,
        col: [u8; 3],
    ) -> Result<()> {
        let w = (size * 0.14).max(3.0);
        let p = |dx: f64, dy: f64| Point::new(cx + dx * size, cy + dy * size);
        let is_left = [12, 16, 17, 75, 76, 102, 105, 112, 115, 118, 1002, 1006].contains(&turn_type);
        let is_right = [13, 19, 6, 43, 73, 74, 101, 104, 111, 114, 117, 123, 124, 1003, 1007]
            .contains(&turn_type);
        if turn_type == 14 {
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

pub(crate) fn resolve_traffic_light(state: &ClusterUiState) -> (bool, bool, bool, bool) {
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

fn resolve_worldview_mode_label(state: &ClusterUiState, ko: bool) -> &'static str {
    if state.worldview_active {
        return match state.worldview_intent {
            1 => if ko { "좌측 차로변경" } else { "Lane Change L" },
            2 => if ko { "우측 차로변경" } else { "Lane Change R" },
            3 => if ko { "교차로 좌회전" } else { "Left Turn" },
            4 => if ko { "교차로 우회전" } else { "Right Turn" },
            5 => if ko { "신호 · 정지 제어" } else { "Stop Control" },
            _ => if ko { "월드뷰 FSD" } else { "WorldView FSD" },
        };
    }
    if matches!(state.cruise_display_state, CruiseDisplayState::Engaged)
        || state.lfa_active.unwrap_or(false)
    {
        if ko { "오토파일럿" } else { "Autopilot" }
    } else if ko {
        "주행 대기"
    } else {
        "Standby"
    }
}

fn resolve_signal_note(state: &ClusterUiState, ko: bool) -> &'static str {
    match state.worldview_flash_state {
        1 => return if ko { "점멸 접근" } else { "Flashing" },
        2 => return if ko { "점멸 정지" } else { "Flash Stop" },
        3 => return if ko { "재출발 준비" } else { "Proceed" },
        _ => {}
    }
    let (r, y, g, l) = resolve_traffic_light(state);
    if r {
        if ko { "적신호 정지" } else { "Red Signal" }
    } else if y {
        if ko { "황신호 주의" } else { "Yellow Signal" }
    } else if l {
        if ko { "직진 · 좌회전" } else { "Green + Left" }
    } else if g {
        if ko { "녹신호 진행" } else { "Green Signal" }
    } else {
        ""
    }
}

fn resolve_auto_percent(state: &ClusterUiState) -> Option<f64> {
    if let Some(p) = state.engaged_prob.filter(|v| v.is_finite() && *v > 0.0) {
        return Some((p * 100.0).clamp(0.0, 100.0));
    }
    if let Some(r) = state.trip_report.as_ref() {
        if r.auto_ratio_percent.is_finite() && r.auto_ratio_percent > 0.0 {
            return Some(r.auto_ratio_percent.clamp(0.0, 100.0));
        }
    }
    None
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

        // Scene 1: Intersection red light hold (original Tesla FSD design)
        let mut s1 = ClusterUiState::default();
        s1.onroad = true;
        s1.car_fingerprint = "HYUNDAI_IONIQ_5_PE".into();
        s1.gear_text = Some("D".into());
        s1.speed_kph = 0.0;
        s1.display_speed_kph = Some(0.0);
        s1.cruise_kph = Some(80);
        s1.cruise_display_state = CruiseDisplayState::Engaged;
        s1.lfa_active = Some(true);
        s1.accel_mps2 = -0.8;
        s1.brake = 0.45;
        s1.steering_angle_deg = Some(-6.0);
        s1.cruise_gap = Some(3);
        s1.speed_limit_kph = Some(60);
        s1.fuel_gauge = Some(18.0);
        s1.cpu_temp_c = Some(12.0);
        s1.engaged_prob = Some(0.87);
        s1.lane_width_m = 3.5;
        s1.traffic_state = 1;
        s1.noo_light = 1;
        s1.noo_stop_line_m = Some(15.0);
        s1.noo_crosswalk_m = Some(17.5);
        s1.noo_left_line = 3;
        s1.noo_right_line = 2;
        s1.worldview_connected = true;
        s1.worldview_active = true;
        s1.worldview_align = 0;
        s1.worldview_intent = 0;
        s1.worldview_n_lanes = 5;
        s1.worldview_n_agents = 5;
        s1.worldview_infer_ms = 6.2;
        s1.detected_vehicles = vec![
            DetectedVehicle {
                label: "lead".into(),
                longitudinal_m: 26.0,
                lateral_m: 0.0,
                primary: true,
                probability: 0.96,
                ..Default::default()
            },
            DetectedVehicle {
                label: "truck".into(),
                longitudinal_m: 36.0,
                lateral_m: -3.5,
                probability: 0.92,
                ..Default::default()
            },
            DetectedVehicle {
                label: "motorcycle".into(),
                longitudinal_m: 23.0,
                lateral_m: 3.2,
                probability: 0.9,
                ..Default::default()
            },
            DetectedVehicle {
                label: "pedestrian".into(),
                longitudinal_m: 18.0,
                lateral_m: -4.2,
                probability: 0.88,
                ..Default::default()
            },
            DetectedVehicle {
                label: "car".into(),
                longitudinal_m: 46.0,
                lateral_m: 3.4,
                probability: 0.85,
                ..Default::default()
            },
        ];
        s1.navi_live = Some(NaviLiveState {
            current: Some(NaviGuidanceInfo {
                distance_m: 350,
                turn_type: 12,
                road_name: "강변북로 구리 방면".into(),
                main_text: "강변북로 구리 방면".into(),
                ..Default::default()
            }),
            next: Some(NaviGuidanceInfo {
                distance_m: 800,
                turn_type: 13,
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
        std::fs::write(out_dir.join("mode8_v2_stopped.rgba"), &f1.rgba).expect("write s1");

        // Scene 2: Highway FSD cruising 88 km/h with sweeping left lane-change carpet
        let mut s2 = s1.clone();
        s2.speed_kph = 88.0;
        s2.display_speed_kph = Some(88.0);
        s2.cruise_kph = Some(100);
        s2.speed_limit_kph = Some(100);
        s2.brake = 0.0;
        s2.accel_mps2 = 1.45;
        s2.left_signal = true;
        s2.steering_angle_deg = Some(-14.0);
        s2.planned_curvature_m_inv = Some(0.0042);
        s2.noo_light = 0;
        s2.traffic_state = 0;
        s2.noo_stop_line_m = None;
        s2.noo_crosswalk_m = None;
        s2.worldview_intent = 1; // Left lane change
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
        std::fs::write(out_dir.join("mode8_v2_cruising.rgba"), &f2.rgba).expect("write s2");
    }
}
