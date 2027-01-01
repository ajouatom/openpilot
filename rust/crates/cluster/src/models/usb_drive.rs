/// Inputs only the direct-USB driving screen reads (carrot `modern_usb.py`).
#[expect(clippy::struct_excessive_bools, reason = "flat source UI state")]
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct UsbDriveInput {
    pub driver_override: bool,
    pub pedal_override: bool,
    pub brake_lights: bool,
    /// `None` in replays, where only the lateral state is known.
    pub path_engaged: Option<bool>,
    pub path_slowdown_kph: Option<f64>,
    pub blindspot_confirmed: [bool; 2],
    pub cpu_temp_current: bool,
    pub network_type: String,
    pub network_strength: u8,
    pub gps_fix: bool,
    pub external_route_active: bool,
    pub active_carrot: i64,
    /// Posted limit (`None` on older senders) and metres remaining.
    pub speed_camera: Option<(Option<i64>, i64)>,
    /// The selected manoeuvre (`xTurnInfo` 1..=8) and metres to it.
    pub turn_guide: Option<(i64, i64)>,
    /// "Carrot+": mode 3 is steering.
    pub carrot_plus: bool,
    pub eyes: Option<DriverEyes>,
}

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct DriverEyes {
    pub label: String,
    pub x: f64,
    pub y: f64,
    /// `None` when the eyelid is unknown: no pupil.
    pub left: Option<f64>,
    pub right: Option<f64>,
}

impl Default for UsbDriveInput {
    fn default() -> Self {
        Self {
            driver_override: false,
            pedal_override: false,
            brake_lights: false,
            path_engaged: None,
            path_slowdown_kph: None,
            blindspot_confirmed: [false; 2],
            cpu_temp_current: true,
            network_type: "?".into(),
            network_strength: 0,
            gps_fix: false,
            external_route_active: false,
            active_carrot: 0,
            speed_camera: None,
            turn_guide: None,
            carrot_plus: false,
            eyes: None,
        }
    }
}
