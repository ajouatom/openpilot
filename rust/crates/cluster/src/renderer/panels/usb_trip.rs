//! Trip summary of the USB driving screen (carrot `modern_usb.py`).
use super::CardStyle;
use crate::models::{ClusterUiState, TripReportState};
use crate::renderer::display::{display_speed, format_navi_distance, speed_unit};
use crate::renderer::tokens::TRIP_REPORT_PANEL_X;
use crate::renderer::usb_drive::Type;
use crate::renderer::{ClusterUiRenderer, Rect, Result};

const WHITE: [u8; 3] = [247, 245, 242];
const GOLD: [u8; 3] = [245, 200, 76];
const MUTED: [u8; 3] = [170, 182, 198];
const GROUND: [u8; 3] = [14, 18, 24];

impl ClusterUiRenderer {
    pub(super) fn draw_usb_trip_report(&mut self, state: &ClusterUiState) -> Result<()> {
        let default = TripReportState::default();
        let report = state.trip_report.as_ref().unwrap_or(&default);
        let x = self.information_panel_x(TRIP_REPORT_PANEL_X);
        let ko = self.language == "ko";
        let plain = Type {
            shadow: false,
            ..Type::PLAIN
        };
        let right = Type { align: 1., ..plain };
        self.gfx.rectangle(Rect::new(x, 0., 796., 480.), GROUND)?;
        self.gfx
            .rectangle(Rect::new(x + 485., 25., 2., 430.), [52, 61, 72])?;
        let title = if ko { "주행 요약" } else { "DRIVE" };
        self.usb_type(title, [x + 33., 49.], 33., WHITE, plain)?;
        let time = super::summary::trip_format_time(report.duration_s)?;
        let clock = Type {
            heavy: true,
            room: 245.,
            ..right
        };
        self.usb_type(&time, [x + 451., 49.], 43., GOLD, clock)?;
        let unit = speed_unit(self.is_metric);
        let speed = |kph| format!("{:.1} {unit}", display_speed(kph, self.is_metric));
        let metrics = [
            (
                "거리",
                "Distance",
                format_navi_distance(report.distance_m, self.is_metric),
            ),
            ("평균속도", "Average", speed(report.average_speed_kph)),
            (
                "자동주행",
                "Assisted",
                format!("{:.0}%", report.auto_ratio_percent),
            ),
            ("최고속도", "Maximum", speed(report.max_speed_kph)),
            (
                "최대가속",
                "Max accel",
                format!("{:+.2} m/s²", report.max_accel_mps2),
            ),
            (
                "최대감속",
                "Max decel",
                format!("{:+.2} m/s²", report.max_decel_mps2),
            ),
        ];
        let value_style = Type {
            heavy: true,
            room: 199.,
            ..plain
        };
        let cells = [
            [33., 114.],
            [251., 114.],
            [33., 213.],
            [251., 213.],
            [33., 312.],
            [251., 312.],
        ];
        for ((kr, en, value), [left, top]) in metrics.into_iter().zip(cells) {
            let label = if ko { kr } else { en };
            self.usb_type(label, [x + left, top], 24., MUTED, plain)?;
            self.usb_type(&value, [x + left, top + 43.], 42., WHITE, value_style)?;
        }
        let labels = if ko {
            ["급가속", "급감속", "급코너"]
        } else {
            ["Accel", "Brake", "Corner"]
        };
        let counts = [
            report.hard_accel_count,
            report.hard_brake_count,
            report.hard_corner_count,
        ];
        for ((label, count), left) in labels.into_iter().zip(counts).zip([0., 150., 300.]) {
            self.usb_type(label, [x + 33. + left, 430.], 24., MUTED, plain)?;
            let color = if count == 0 { WHITE } else { GOLD };
            self.usb_type(
                &count.to_string(),
                [x + 145. + left, 430.],
                33.,
                color,
                right,
            )?;
        }
        let system = self.stats.sample(self.started.elapsed().as_secs_f64());
        let ground = [GROUND[0], GROUND[1], GROUND[2], 255];
        self.draw_system_health_card(
            state,
            &system,
            Rect::new(x + 497., 9., 284., 459.),
            CardStyle {
                background: ground,
                outline: [35, 43, 54, 255],
                text: [WHITE[0], WHITE[1], WHITE[2], 255],
                muted: [MUTED[0], MUTED[1], MUTED[2], 255],
                target: ground,
            },
        )
    }
}
