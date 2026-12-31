use crate::{params::Read, Error};
use serde::{Deserialize, Serialize};
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct RealtimeParams {
    pub record_audio: bool,
    pub is_metric: bool,
    pub always_on_dm: bool,
    /// DmPreviewAlways: the C4 driver preview shows without cruise too.
    #[serde(default)]
    pub dm_preview_always: bool,
    /// Driver monitoring is off: by the setting, or for this drive (3x
    /// CANCEL).
    #[serde(default)]
    pub dm_off: bool,
}
impl RealtimeParams {
    pub fn read(params: &impl Read) -> Result<Self, Error> {
        Ok(Self {
            record_audio: params.boolean("RecordAudio")?,
            is_metric: params.boolean("IsMetric")?,
            always_on_dm: params.boolean("AlwaysOnDM")?,
            dm_preview_always: params.boolean("DmPreviewAlways")?,
            dm_off: !params.boolean("DriverMonitoringEnabled")?
                || params.boolean("DriverMonitoringSessionDisabled")?,
        })
    }
}
#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize)]
pub struct CarConfig {
    pub alpha_longitudinal_available: bool,
    pub max_lateral_accel: f64,
    pub openpilot_longitudinal_control: bool,
}
impl CarConfig {
    pub fn decode(bytes: &[u8]) -> Result<Self, Error> {
        let reader =
            capnp::serialize::read_message(&mut std::io::Cursor::new(bytes), Default::default())?;
        let cp = reader.get_root::<openpilot_cereal::car_capnp::car_params::Reader<'_>>()?;
        Ok(Self {
            alpha_longitudinal_available: cp.get_alpha_longitudinal_available(),
            max_lateral_accel: f64::from(cp.get_max_lateral_accel()),
            openpilot_longitudinal_control: cp.get_openpilot_longitudinal_control(),
        })
    }
}
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Badge {
    pub text: String,
    pub style: String,
}
impl From<openpilot_jetlink::status::Badge> for Badge {
    fn from(value: openpilot_jetlink::status::Badge) -> Self {
        Self {
            text: value.text,
            style: value.style,
        }
    }
}
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct ModelStatus {
    pub compiled: bool,
    pub compile_pending: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub delivery_badge: Option<Badge>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub recovery_badge: Option<Badge>,
    /// Where and why the eGPU load, or its installation, last stopped.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub egpu_detail: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub jetlink_badge: Option<Badge>,
    /// The Jetson's USB CAN adapter is connected to this comma (can_badge.rs).
    #[serde(default)]
    pub can_link: bool,
}
#[derive(Clone, Debug, Default, Serialize)]
pub struct SlowParams {
    pub car: Option<CarConfig>,
    pub has_longitudinal_control: bool,
    pub show_debug_ui: i32,
    pub show_date_time: i32,
    pub show_radar_info: i32,
    pub show_brightness_ratio: f64,
    /// ScreenOn = 0 (screen_on.rs; the C4 gate is in device.rs).
    pub screen_off: bool,
    pub show_model_view: i32,
    pub share_data: bool,
    pub show_camera_with_cluster: bool,
    /// GpsSpeedCalib (carrot-man speed_calib.rs): the toggle, then the
    /// learned true speed / vEgo and the stored samples (both 0 while off).
    pub gps_speed_calib: bool,
    pub gps_speed_ratio: f64,
    pub gps_speed_samples: f64,
    /// ObdBleDongle: the C4 side column shows obdData (obd_side.rs).
    pub obd_ble_dongle: bool,
    pub usbgpu_present: bool,
    pub usbgpu_compiled: bool,
    pub usbgpu_compile_pending: bool,
    pub usbgpu_loading: bool,
    pub usbgpu_active: bool,
    pub usbgpu_startup_failed: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub delivery_badge: Option<Badge>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub recovery_badge: Option<Badge>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub egpu_detail: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub jetlink_badge: Option<Badge>,
    /// The Jetson's USB CAN adapter is connected to this comma (can_badge.rs).
    pub can_link: bool,
    /// A non-default internal model running (white) or chosen but not loaded
    /// (red); none for CD210.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub internal_model_badge: Option<Badge>,
}

/// The badge for drivingd's InternalDrivingModelStatus (ids such as cheddar
/// or popv2; the badge shows the id in capitals).
fn internal_model_badge(bytes: Option<&[u8]>) -> Option<Badge> {
    let status: serde_json::Value = serde_json::from_slice(bytes?).ok()?;
    let badge = |text: String, style: &str| Badge {
        text,
        style: style.into(),
    };
    let selected = status["selected"].as_str().unwrap_or("cd210");
    let running = status["running"].as_str().unwrap_or("cd210");
    if running != selected && selected != "cd210" {
        Some(badge(format!("{} ERROR", selected.to_uppercase()), "error"))
    } else if running != "cd210" {
        Some(badge(running.to_uppercase(), "ready"))
    } else {
        None
    }
}

impl SlowParams {
    pub fn refresh(&mut self, params: &impl Read, models: ModelStatus) -> Result<(), Error> {
        if let Some(bytes) = params.bytes("CarParamsPersistent")? {
            let car = CarConfig::decode(&bytes)?;
            self.has_longitudinal_control = if car.alpha_longitudinal_available {
                params.boolean("AlphaLongitudinalEnabled")?
            } else {
                car.openpilot_longitudinal_control
            };
            self.car = Some(car);
        }
        self.show_debug_ui = params.integer("ShowDebugUI")?;
        self.show_date_time = params.integer("ShowDateTime")?;
        self.show_radar_info = params.integer("ShowRadarInfo")?;
        self.show_brightness_ratio = f64::from(params.integer("ShowCustomBrightness")?) / 100.0;
        self.screen_off = crate::screen_on::param_off(params.bytes("ScreenOn")?.as_deref());
        self.show_model_view = params.integer("ShowModelView")?;
        self.share_data = params.boolean("ShareData")?;
        self.show_camera_with_cluster = params.integer("ShowCameraWithCluster")? == 1;
        self.gps_speed_calib = params.boolean("GpsSpeedCalib")?;
        (self.gps_speed_ratio, self.gps_speed_samples) = if self.gps_speed_calib {
            (
                params.float("GpsSpeedRatio").unwrap_or(0.0),
                params.float("GpsSpeedRatioWeight").unwrap_or(0.0),
            )
        } else {
            (0.0, 0.0)
        };
        self.obd_ble_dongle = params.boolean("ObdBleDongle")?;
        self.usbgpu_present = params.boolean("UsbGpuPresent")?;
        self.usbgpu_compiled = models.compiled;
        self.usbgpu_compile_pending = models.compile_pending;
        self.delivery_badge = models.delivery_badge;
        self.recovery_badge = models.recovery_badge;
        self.egpu_detail = models.egpu_detail;
        self.jetlink_badge = models.jetlink_badge;
        self.can_link = models.can_link;
        self.usbgpu_loading = params.boolean("UsbGpuLoading")?;
        self.usbgpu_active = params.boolean("UsbGpuActive")?;
        self.usbgpu_startup_failed = params.boolean("UsbGpuStartupFailed")?;
        self.internal_model_badge =
            internal_model_badge(params.bytes("InternalDrivingModelStatus")?.as_deref());
        Ok(())
    }
}

#[cfg(test)]
mod internal_model_badge_tests {
    use super::internal_model_badge;

    fn badge(json: &str) -> Option<(String, String)> {
        internal_model_badge(Some(json.as_bytes())).map(|badge| (badge.text, badge.style))
    }

    #[test]
    fn shows_cheddar_and_a_failed_choice_but_not_cd210() {
        assert_eq!(
            badge(r#"{"selected":"cheddar","running":"cheddar","error":null}"#),
            Some(("CHEDDAR".into(), "ready".into()))
        );
        assert_eq!(
            badge(r#"{"selected":"cheddar","running":"cd210","error":"load: x"}"#),
            Some(("CHEDDAR ERROR".into(), "error".into()))
        );
        assert_eq!(
            badge(r#"{"selected":"cd210","running":"cd210","error":null}"#),
            None
        );
        assert_eq!(
            badge(r#"{"selected":"popv2","running":"popv2","error":null}"#),
            Some(("POPV2".into(), "ready".into()))
        );
        assert_eq!(
            badge(r#"{"selected":"popv2","running":"cd210","error":"model files: x"}"#),
            Some(("POPV2 ERROR".into(), "error".into()))
        );
        assert_eq!(internal_model_badge(None).map(|badge| badge.text), None);
    }
}
