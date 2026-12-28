"""Wide USB driving HUD. The existing renderer owns all inputs and non-driving screens."""
from pathlib import Path
from dataclasses import replace
import time

import cluster_renderer as cr
from cluster_renderer import rl, rl_color

WHITE = (247, 245, 242)
GREEN = (82, 242, 154)
GOLD = (255, 204, 68)
MUTED = (170, 182, 198)
INK = (6, 10, 14)
FONT_DIR = Path(__file__).parent / "assets/fonts"


def renderer_for(base, *, live=False):
    class DriveRenderer(base):
        _drive = False
        _faces = None

        def open(self, *args, **kwargs):
            result = super().open(*args, **kwargs)
            if self._faces is not None:
                return result
            self._faces = {}
            for weight, size in ((800, 64), (900, 160)):
                file = FONT_DIR / f"CarrotHUD{weight}.ttf"
                if not file.is_file():
                    break
                codes = list(range(32, 127)) + [176, 178, 183]
                if weight == 800:
                    codes.extend(sorted(set(map(ord, "시간주행거리평균속도최고자동가감급코너시스템월화수목금토일온메모리저장공간분초장치각조향정지출발상태대기정보요약제어디바이스설"))))
                    self._glyphs = frozenset(codes)
                buf = rl.ffi.new("int[]", codes)
                face = rl.load_font_ex(str(file), size, rl.ffi.cast("int *", buf), len(codes))
                if not face.texture.id or face.baseSize != size:
                    break
                rl.set_texture_filter(face.texture, rl.TextureFilter.TEXTURE_FILTER_BILINEAR)
                self._faces[weight] = face
            return result

        def _close_resources(self):
            if self._faces:
                for face in self._faces.values():
                    rl.unload_font(face)
            self._faces = None
            super()._close_resources()

        def _modern(self, state):
            return (self._faces and len(self._faces) == 2 and state.onroad and state.gear_text in ("D", *"12345678")
                    and self.screen_mode in (cr.CLUSTER_SCREEN_MODE_DEFAULT, cr.CLUSTER_SCREEN_MODE_TRIP_REPORT,
                                             cr.CLUSTER_SCREEN_MODE_NAV_MODEL))

        def _font_for_text(self, text):
            if self._drive and all(ord(c) in self._glyphs for c in text):
                return self._faces[800]
            return super()._font_for_text(text)

        def render(self, state, signal_lights=None):
            self._drive = self._modern(state)
            try:
                super().render(state, signal_lights)
            finally:
                self._drive = False

        def _scene_for_state(self, state, highlight_lane_lit, theme):
            scene = super()._scene_for_state(state, highlight_lane_lit, theme)
            if not self._drive or not scene.planned_path:
                return scene
            # Reuse the projected path edges, including the existing cut-off at a blocking lead.
            edge = next((s for s in scene.planned_path if s.color == theme.path_shadow), None)
            if edge is None:
                return scene
            on = state.lfa_active
            tint = (245, 138, 69) if on else (212, 207, 197)
            strips = [replace(edge, color=(*tint, 61 if on else 31))]
            for side in ("left", "right"):
                outer = getattr(edge, side)
                inner = tuple(replace(a, x=a.x*.94 + b.x*.06, y=a.y*.94 + b.y*.06)
                              for a, b in zip(outer, edge.right if side == "left" else edge.left))
                strips.append(replace(edge, **{side: outer, "right" if side == "left" else "left": inner},
                                      color=(*tint, 240 if on else 180)))
            strips.extend(s for s in scene.planned_path if s.color not in
                          (theme.path_shadow, theme.path_body, theme.path_highlight))
            return replace(scene, planned_path=tuple(strips))

        def _type(self, value, x, y, size, color=WHITE, *, align=.0, heavy=False, shadow=True, room=0):
            text = str(value)
            face = self._faces[900 if heavy else 800]
            spacing = -size * .025
            extent = rl.measure_text_ex(face, text, size, spacing)
            if room and extent.x > room:
                size *= room / extent.x
                spacing = -size * .025
                extent = rl.measure_text_ex(face, text, size, spacing)
            x, y = round(x - extent.x * align), round(y - extent.y * .5)
            if shadow:
                for dx, dy in ((-1, -1), (1, -1), (-1, 2), (1, 2)):
                    rl.draw_text_ex(face, text, rl.Vector2(x + dx, y + dy), size, spacing, rl_color(INK, 210))
            rl.draw_text_ex(face, text, rl.Vector2(x, y), size, spacing, rl_color(color))
            return x + extent.x, y + extent.y * .8

        def _draw_speed_block(self, state, *, tpms_offset_x=0.0):
            if not self._drive:
                return super()._draw_speed_block(state, tpms_offset_x=tpms_offset_x)
            draw = self._type
            speed = state.display_speed_kph if state.display_speed_kph is not None else state.speed_kph
            value = round(cr.display_speed(cr.clamp(speed, 0., cr.MAX_SPEED_KPH), self.is_metric))
            theme = self._current_theme()
            cruise = self._cruise_set_visible(state)
            override_visible = cruise and state.cruise_override_kph is not None
            draw(self._cruise_set_speed_text(state), 17, 199, 77,
                 self._cruise_set_color(state, theme) if cruise else MUTED, heavy=True, room=116 if override_visible else 196)
            if override_visible:
                target = round(cr.display_speed(state.cruise_override_kph, self.is_metric))
                reason = state.cruise_override_label or ""
                tint = {1: cr.GREEN, 2: cr.CRUISE_OVERRIDE_APPLY_COLOR, 3: cr.VEHICLE_NAVI, 4: cr.AMBER}
                draw(target, 181, 205, 50, tint.get(state.cruise_override_color_mode, GOLD), heavy=True, align=.5, room=81)
                if reason.isascii():
                    draw(reason, 181, 241, 25, align=.5, room=98)
                else:
                    self._draw_text_with_stroke(self._ellipsize_text(reason, 23, 98), 181, 241, 23, WHITE, INK, 2, anchor="center")
            right, baseline = draw(value, 110, 328, 202, align=.5, heavy=True, room=211)
            draw(cr.speed_unit(self.is_metric), right + 6, baseline - 10, 25)
            draw(state.gear_text, 34, 435, 46, heavy=True)
            mode = state.carrot_cruise_label
            color = state.carrot_cruise_color
            if color is None:
                mode = self._text(cr.SPEED_DRIVING_MODE_STYLES[state.driving_mode][0]) if state.driving_mode in cr.SPEED_DRIVING_MODE_STYLES else ""
            elif color == (0, 255, 0, 230):
                color = GREEN
            if mode.isascii():
                draw(mode, 81, 435, 43, color or WHITE, heavy=True, room=169)
            else:
                self._draw_text_with_stroke(self._ellipsize_text(mode, 30, 163),81,435,30,state.carrot_cruise_color or WHITE,INK,2)
            if state.cruise_gap:
                for i in range(4):
                    self._rounded_rect(266 + i * 29, 428, 24, 14, 5, WHITE if i < state.cruise_gap else (82, 85, 87))
            if state.speed_limit_kph is not None:
                limit = str(round(cr.display_speed(state.speed_limit_kph, self.is_metric)))
                for r, color in ((47, WHITE), (44, (199, 39, 36)), (34, WHITE)):
                    rl.draw_circle(853, 64, r, rl_color(color))
                draw(limit, 853, 65, 43, INK, heavy=True, align=.5, shadow=False, room=58)
            rl.rl_push_matrix()
            rl.rl_translatef(1010, 60, 0.)
            rl.rl_scalef(1.65, 1.65, 1.)
            rl.rl_translatef(-cr.SPEED_MODEL_TRAFFIC_CENTER_X, -cr.SPEED_MODEL_TRAFFIC_CENTER_Y, 0.)
            self._draw_model_traffic_state(state.traffic_state)
            rl.rl_pop_matrix()
            self._draw_ev_mode_indicator(state, center_x=right + 37, center_y=baseline - 45)
            rl.rl_push_matrix()
            rl.rl_translatef(tpms_offset_x, 0., 0.)
            self._draw_tpms_status(state)
            rl.rl_pop_matrix()
            curve = state.vehicle_navi_curve_speed_kph
            if curve is not None and 0 < curve < 250:
                draw(f"{'RAMP' if state.vehicle_navi_curve_is_ramp else 'CURVE'} {cr.display_speed(curve,self.is_metric):.0f}",
                     900, 144, 28, cr.VEHICLE_NAVI, align=1.)
            if state.vehicle_navi_junction_badge:
                self._draw_text_with_stroke(state.vehicle_navi_junction_badge, 850, 181, 25, cr.VEHICLE_NAVI,
                                            INK, 2, anchor="center")

        def _draw_accel_block(self, state):
            if not self._drive:
                super()._draw_accel_block(state)

        def _draw_steering_output_block(self, state):
            if not self._drive:
                super()._draw_steering_output_block(state)

        def _draw_drive_status(self, state):
            if not self._drive:
                return super()._draw_drive_status(state)
            self._draw_lfa_status_icon(state, 100)
            if state.center_clock_text:
                self._type(state.center_clock_text[:5], 121, 54, 59, heavy=True)
                date = (time.strftime("%m-%d") + "(" + "월화수목금토일"[time.localtime().tm_wday] + ")"
                        if self.language == cr.CLUSTER_LANGUAGE_KO else time.strftime("%m-%d %a"))
                self._type(date, 123, 100, 32)
            if hasattr(self, "host_health"):
                from hud_health import NORMAL, temperature_label
                temp, color = temperature_label(self.host_health)
                if color == NORMAL:
                    color = GREEN
                rl.draw_circle(320, 91, 6, rl_color(color))
                self._type("jetSON  " + temp, 336, 91, 29, color)
                self.host_badge_drawn = True
            elif state.egpu_active or state.external_compute_label:
                self._type("eGPU" if state.egpu_active else state.external_compute_label, 310, 91, 30, GREEN)
            cpu = state.cpu_temp_c
            if cpu is not None:
                self._type(f"CPU {cpu:.0f}°", 312, 51, 29)
            nav = cr.navigation_status_presentation(state.vehicle_navi_available,
                    state.external_nav_active or bool(state.navi_dashboard and state.navi_dashboard.connected))
            if nav:
                self._type(nav[0], 447, 51, 28, room=145)
            if not (state.alert and state.alert.size):
                self._draw_eyes(self._eye_sample())
            if not state.network_connected:
                self._type("Wi-Fi ?", 729, 51, 26, GOLD)

        _eye_source = None

        def _eye_sample(self):
            if not live:
                return None
            if hasattr(self, "host_health"):
                from hud_protocol import read_snapshot
                snapshot = read_snapshot()
                if snapshot:
                    received, data = snapshot
                    eyes = data.get("dm_eyes")
                    if eyes and 0 <= time.monotonic() - received < eyes[0]:
                        return eyes
                return None
            if self._eye_source is None:
                from usb_dm import EyeSource
                self._eye_source = EyeSource()
            return self._eye_source.sample()

        def _draw_eyes(self, sample):
            if not sample:
                return
            _, label, x, y, left, right = sample
            cx, cy = 941, cr.TPMS_STATUS_VALUE_CENTER_Y - 13
            pearl, unknown = (244, 237, 223), (145, 145, 153)
            warning = label in ("DM ALERT", "DM LIMIT")
            color = (255, 151, 105) if warning else pearl if label == "DM FACE" else unknown
            if label == "DM HANDS":
                color = (160, 204, 229)
                rl.draw_ring(rl.Vector2(cx, cy), 21, 24, 0, 360, 32, rl_color(color))
                for dx, dy in ((-21,-5), (21,-5), (0,21)):
                    rl.draw_line_ex(rl.Vector2(cx,cy), rl.Vector2(cx+dx,cy+dy), 3, rl_color(color))
            else:
                # Match the original pearl eyes. An unknown eyelid has no pupil.
                for ex, openness in ((cx - 25, left), (cx + 25, right)):
                    h = 46 * (openness if openness is not None else 1)
                    eye = color if warning or openness is not None else unknown
                    rl.draw_rectangle_rounded(rl.Rectangle(ex-19, cy-h/2-1, 38, h+2), 1, 12, rl_color(INK))
                    rl.draw_rectangle_rounded(rl.Rectangle(ex-18, cy-h/2, 36, h), 1, 12, rl_color(eye))
                    if openness is not None and openness > .22:
                        px, py = ex + x * 6.72, cy + y * h * .12
                        rl.draw_rectangle_rounded(rl.Rectangle(px-9, py-h*.24, 18, h*.48), 1, 10, rl_color((58,53,48)))
                        rl.draw_circle_v(rl.Vector2(px+3,py-h*.096), min(18,h*.48)*.14, rl_color(pearl))
            self._type(label, cx, cy + 37, 21, color, align=.5)

        def _camera_vehicle_metric(self, vehicle, radar_info_mode, marker, ring_base, lead_one, lead_two):
            if not (self._drive and cr.vehicle_has_lead_one_metrics(vehicle) and not vehicle.cut_in):
                return super()._camera_vehicle_metric(vehicle, radar_info_mode, marker, ring_base, lead_one, lead_two)
            stopped = cr.camera_overlay_vehicle_is_stopped(vehicle)
            if not stopped and not cr.radar_info_shows_vehicle(radar_info_mode):
                return None
            x = marker.x + marker.width * .5
            lines = []
            if not stopped and vehicle.absolute_speed_kph is not None:
                speed = cr.display_speed(vehicle.absolute_speed_kph, self.is_metric)
                lines.append(cr.VehicleMetricLine(f"{speed:.0f} {cr.speed_unit(self.is_metric)}", x, marker.y - 24, 37))
            if vehicle.longitudinal_m is not None:
                distance = cr.format_radar_distance(vehicle.longitudinal_m, self.is_metric)
                lines.append(cr.VehicleMetricLine(distance, x, marker.y + marker.height + 25, 39))
            return cr.VehicleMetricLabel(vehicle, tuple(lines), GOLD, 1.5) if lines else None

        def _draw_vehicle_metric_labels(self, labels, bounds=None):
            if self._drive and bounds is None:
                labels = [
                    replace(label, color=GOLD, lines=tuple(
                        replace(line, size=37, y=label.lines[-1].y - 8 - i * 40)
                        for i, line in enumerate(label.lines)))
                    if cr.vehicle_has_lead_one_metrics(label.vehicle) and not label.vehicle.cut_in else label
                    for label in labels
                ]
            return super()._draw_vehicle_metric_labels(labels, bounds)

        def _draw_center_clock(self, state, **kwargs):
            if not self._drive:
                return super()._draw_center_clock(state, **kwargs)

        def _draw_git_status(self, status, network_address=None, actual_fps=None):
            if not self._drive:
                return super()._draw_git_status(status, network_address, actual_fps)
            if network_address:
                self._type(network_address, 862, 444, 23, align=1., room=170)
            if actual_fps:
                self._type(f"{actual_fps:.1f} Hz", 862, 413, 22, align=1.)

        def _draw_trip_report_panel_contents(self, state):
            if not self._modern(state):
                return super()._draw_trip_report_panel_contents(state)
            report = state.trip_report or cr.TripReportState()
            x = self._information_panel_x(cr.TRIP_REPORT_PANEL_X)
            ko = self.language == cr.CLUSTER_LANGUAGE_KO
            def text(value, dx, y, size, color=WHITE, **kw):
                self._type(value, x + dx, y, size, color, shadow=False, **kw)
            rl.draw_rectangle(int(x), 0, 796, 480, rl_color((14, 18, 24)))
            rl.draw_rectangle(int(x+485), 25, 2, 430, rl_color((52, 61, 72)))
            text("주행 요약" if ko else "DRIVE", 33, 49, 33)
            text(self._trip_format_time(report.duration_s), 451, 49, 43, GOLD, heavy=True, align=1., room=245)
            unit = cr.speed_unit(self.is_metric)
            metrics = (
                ("거리", "Distance", self._format_navi_distance(report.distance_m)),
                ("평균속도", "Average", f"{cr.display_speed(report.average_speed_kph, self.is_metric):.1f} {unit}"),
                ("자동주행", "Assisted", f"{report.auto_ratio_percent:.0f}%"),
                ("최고속도", "Maximum", f"{cr.display_speed(report.max_speed_kph, self.is_metric):.1f} {unit}"),
                ("최대가속", "Max accel", f"{report.max_accel_mps2:+.2f} m/s²"),
                ("최대감속", "Max decel", f"{report.max_decel_mps2:+.2f} m/s²"),
            )
            for i, (kr, en, value) in enumerate(metrics):
                left, top = 33 + i % 2 * 218, 114 + i // 2 * 99
                text(kr if ko else en, left, top, 24, MUTED)
                text(value, left, top+43, 42, heavy=True, room=199)
            for i, (label, count) in enumerate(zip(("급가속", "급감속", "급코너") if ko else ("Accel", "Brake", "Corner"),
                    (report.hard_accel_count, report.hard_brake_count, report.hard_corner_count))):
                text(label, 33 + i * 150, 430, 24, MUTED)
                text(count, 145 + i * 150, 430, 33, GOLD if count else WHITE, align=1.)
            old = self._drive
            self._drive = True
            try:
                self._draw_system_health_card(state, self._system_stats.sample(), x+497, 9, 284, 459,
                                              panel_bg=(14,18,24), panel_outline=(35,43,54), text_color=WHITE,
                                              muted_color=MUTED, target_fill=(14,18,24))
            finally:
                self._drive = old

    return DriveRenderer
