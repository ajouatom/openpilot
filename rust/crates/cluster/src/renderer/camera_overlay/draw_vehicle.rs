use super::{
    vehicle::{vehicle_frame, vehicle_overlay_label},
    CameraOverlayProjection,
};
use crate::{
    renderer::{
        display::{display_speed, format_radar_distance, speed_unit},
        tokens::{CAMERA_OVERLAY_FRAME_ROUND_SEGMENTS, LEAD_ONE_DISTANCE_FONT_SIZE},
        usb_drive::lead_text_color,
        with_alpha,
        world::{
            camera_overlay_vehicle_coin_colors, camera_overlay_vehicle_is_stopped, helpers::Bounds,
            radar_info_shows_vehicle, vehicle_has_lead_one_metrics, MetricLabel, MetricLine,
        },
        ClusterUiRenderer, Error, Rect, Result,
    },
    scene::{
        math::{clamp, rgba_with_alpha},
        VehicleBox,
    },
};

impl ClusterUiRenderer {
    /// # Errors
    /// Returns marker, font measurement or metric label drawing errors.
    pub fn draw_camera_overlay_vehicle<'a>(
        &mut self,
        vehicle: &'a VehicleBox,
        projection: &CameraOverlayProjection,
        shift: f64,
        info_mode: i64,
        labels: Option<&mut Vec<MetricLabel<'a>>>,
    ) -> Result<()> {
        let Some(frame) = vehicle_frame(vehicle, projection, shift, self.camera_overlay.z_offset_m)
        else {
            return Ok(());
        };
        let marker = frame.marker;
        let emphasized = vehicle.primary || vehicle.cut_in;
        let [_, _, ring] =
            camera_overlay_vehicle_coin_colors(vehicle, frame.lead_one, frame.lead_two);
        let confidence = clamp(vehicle.confidence, 0., 1.);
        self.gfx.rounded_lines(
            marker,
            0.20,
            i32::try_from(CAMERA_OVERLAY_FRAME_ROUND_SEGMENTS)
                .map_err(|_| Error::Contract("camera overlay round segments invalid"))?,
            if emphasized { 3.5 } else { 3.0 },
            rgba_with_alpha(ring, 180. + 65. * confidence),
        )?;
        if self.usb.active && vehicle_has_lead_one_metrics(vehicle) && !vehicle.cut_in {
            let label = self.usb_lead_label(vehicle, info_mode, marker);
            if let Some(label) = label {
                if let Some(labels) = labels {
                    labels.push(label);
                } else {
                    let dest = projection.dest;
                    self.draw_vehicle_metric_labels(
                        &[label],
                        Some(Bounds::new(
                            dest.x,
                            dest.y,
                            dest.x + dest.width,
                            dest.y + dest.height,
                        )),
                    )?;
                }
            }
            return Ok(());
        }
        let text = vehicle_overlay_label(vehicle, info_mode, self.is_metric);
        if !text.is_empty() {
            let size = if vehicle_has_lead_one_metrics(vehicle) {
                LEAD_ONE_DISTANCE_FONT_SIZE
            } else if emphasized {
                17.
            } else {
                15.
            };
            let y = if frame.lead_one {
                marker.y - 18.
            } else if frame.lead_two {
                marker.y + marker.height + 16.
            } else {
                marker.y - 12.
            };
            let label = MetricLabel {
                vehicle,
                lines: vec![MetricLine {
                    text,
                    x: marker.x + marker.width * 0.5,
                    y: y.max(14.),
                    size,
                }],
                color: with_alpha(ring, if emphasized { 255 } else { 230 }),
                shadow_offset: 0.,
            };
            if let Some(labels) = labels {
                labels.push(label);
            } else {
                self.draw_vehicle_metric_labels(
                    &[label],
                    Some(Bounds::new(
                        projection.dest.x,
                        projection.dest.y,
                        projection.dest.x + projection.dest.width,
                        projection.dest.y + projection.dest.height,
                    )),
                )?;
            }
        }
        Ok(())
    }

    /// Speed above and distance below the lead, coloured by how close it is.
    fn usb_lead_label<'a>(
        &self,
        vehicle: &'a VehicleBox,
        info_mode: i64,
        marker: Rect,
    ) -> Option<MetricLabel<'a>> {
        let stopped = camera_overlay_vehicle_is_stopped(vehicle);
        if !stopped && !radar_info_shows_vehicle(info_mode) {
            return None;
        }
        let x = marker.x + marker.width * 0.5;
        let mut lines = Vec::new();
        if let Some(kph) = vehicle.absolute_speed_kph.filter(|_| !stopped) {
            let speed = display_speed(kph, self.is_metric);
            lines.push(MetricLine {
                text: format!("{speed:.0} {}", speed_unit(self.is_metric)),
                x,
                y: marker.y - 24.,
                size: 37.,
            });
        }
        if let Some(distance) = vehicle.longitudinal_m {
            lines.push(MetricLine {
                text: format_radar_distance(distance, self.is_metric),
                x,
                y: marker.y + marker.height + 25.,
                size: 39.,
            });
        }
        (!lines.is_empty()).then(|| MetricLabel {
            vehicle,
            lines,
            color: lead_text_color(vehicle, self.usb.ego_kph),
            shadow_offset: 1.5,
        })
    }
}
