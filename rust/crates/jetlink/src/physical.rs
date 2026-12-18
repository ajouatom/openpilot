//! Physical cable admission and negotiated speed policy from the pinned daemon.
use crate::{mobile::config::Mode, peer, Error};
use serde_json::Value;
use std::{fs, io, path::Path};

pub const DATA_ROLE: &str = "/sys/class/usbpd/usbpd0/current_dr";
/// Root-writable: "ufp" makes the controller reconnect as the USB device.
pub const ROLE_MODE: &str = "/sys/class/dual_role_usb/otg_default/mode";
pub const USB_DEVICES: &str = "/sys/bus/usb/devices";

pub fn attached(mode: Mode, data_role: &Path, power_role: &Path) -> bool {
    if matches!(mode, Mode::Auto | Mode::Ios | Mode::Android) {
        match fs::read_to_string(data_role) {
            Ok(value) => return value.trim() == "ufp",
            Err(error) if mode == Mode::Auto && error.kind() == std::io::ErrorKind::NotFound => {}
            Err(_) => return false,
        }
    }
    fs::read_to_string(power_role).is_ok_and(|value| value.trim().starts_with("Source attached"))
}

pub fn device_attached(mode: Mode) -> bool {
    attached(
        mode,
        Path::new(DATA_ROLE),
        Path::new("/sys/class/power_supply/usb/typec_mode"),
    )
}

/// A trimmed sysfs value, None when unreadable.
pub fn role(path: &Path) -> Option<String> {
    fs::read_to_string(path)
        .ok()
        .map(|value| value.trim().to_owned())
}

/// A phone that takes the power-source role can leave the comma as USB host
/// (dfp, sink), where the Jetlink gadget is never seen; on a C4 the phone's own
/// "USB controlled by" setting did not swap it back.
pub fn host_powered(data_role: Option<&str>, power_role: Option<&str>) -> bool {
    data_role == Some("dfp") && power_role == Some("sink")
}

/// An eGPU, or a hub (a dock powers a host port too), keeps the host role.
/// Root hubs are named usbN and only the Jetlink port's controller counts;
/// an unreadable device list counts as present.
pub fn host_needed(usb: &Path) -> bool {
    let hub = || -> io::Result<bool> {
        for entry in fs::read_dir(usb)? {
            let path = entry?.path();
            let name = path
                .file_name()
                .unwrap_or_default()
                .to_string_lossy()
                .into_owned();
            if name.contains('-')
                && !name.contains(':')
                && role(&path.join("bDeviceClass")).as_deref() == Some("09")
                && fs::canonicalize(&path)?
                    .to_string_lossy()
                    .contains("a600000.dwc3")
            {
                return Ok(true);
            }
        }
        Ok(false)
    };
    crate::gadget::egpu_present(usb).unwrap_or(true) || hub().unwrap_or(true)
}

/// Paces the device-role request: only after host_powered held for
/// SETTLE_SECONDS (a dock's hub or an eGPU enumerates meanwhile) and never on
/// a cable where host_needed was seen, RETRY_SECONDS apart, at most
/// MAX_ATTEMPTS per cable. A swap leaves the port empty for 10-20 s, so only
/// UNPLUGGED_SECONDS empty counts as a new cable.
#[derive(Default, Debug)]
pub struct DeviceRole {
    host_since: Option<f64>,
    empty_since: Option<f64>,
    last: Option<f64>,
    attempts: u32,
    host_needed: bool,
}

impl DeviceRole {
    pub const SETTLE_SECONDS: f64 = 10.0;
    pub const RETRY_SECONDS: f64 = 30.0;
    pub const MAX_ATTEMPTS: u32 = 3;
    pub const UNPLUGGED_SECONDS: f64 = 30.0;

    /// `host_needed` is only asked while `host_powered`.
    pub fn step<T>(
        &mut self,
        now: f64,
        data_role: Option<&str>,
        host_powered: bool,
        host_needed: impl FnOnce() -> bool,
        request: impl FnOnce() -> T,
    ) -> Option<T> {
        if matches!(data_role, None | Some("none")) {
            self.host_since = None;
            if now - *self.empty_since.get_or_insert(now) >= Self::UNPLUGGED_SECONDS {
                *self = Self {
                    empty_since: self.empty_since,
                    ..Self::default()
                };
            }
            return None;
        }
        self.empty_since = None;
        self.host_needed = self.host_needed || (host_powered && host_needed());
        if !host_powered || self.host_needed {
            self.host_since = None;
            return None;
        }
        let since = *self.host_since.get_or_insert(now);
        if now - since < Self::SETTLE_SECONDS
            || self.attempts >= Self::MAX_ATTEMPTS
            || self
                .last
                .is_some_and(|last| now - last < Self::RETRY_SECONDS)
        {
            return None;
        }
        self.attempts += 1;
        self.last = Some(now);
        Some(request())
    }
}

/// Root helper: the port can change while it starts, so check again before
/// writing. Ok(false) when nothing was written.
pub fn request_device_role(
    data_role: &Path,
    power_role: &Path,
    mode: &Path,
    usb: &Path,
) -> io::Result<bool> {
    if !host_powered(role(data_role).as_deref(), role(power_role).as_deref()) || host_needed(usb) {
        return Ok(false);
    }
    fs::write(mode, b"ufp\n")?;
    Ok(true)
}

pub fn legacy_usb_peer(peer: &Value) -> bool {
    if !matches!(peer["protocol"].as_u64(), Some(2 | 3)) {
        return false;
    }
    if peer["carrot_host"] == "jetson" && peer["carrot_boot_update_v1"] == true {
        return true;
    }
    (peer["carrot_host"].is_null() || peer["carrot_host"] == "jetson")
        && peer["backend"] == "trt"
        && peer["device"]
            .as_str()
            .is_some_and(|value| value.to_lowercase().contains("orin"))
}

pub fn admit(speed: &str, mode: Mode, peer: &Value, tcp: bool) -> Result<(), Error> {
    let recognized = peer::classify(peer, if tcp { "tcp" } else { "usb" }).is_some();
    if mode == Mode::Auto && !recognized && (tcp || !legacy_usb_peer(peer)) {
        return Err(Error::Contract(
            "unrecognized App HELLO on selected auto transport",
        ));
    }
    let phone_or_mac =
        matches!(mode, Mode::Ios | Mode::Android) || (mode == Mode::Auto && recognized);
    if matches!(speed, "super-speed" | "super-speed-plus")
        || (phone_or_mac && speed == "high-speed")
    {
        if mode == Mode::Auto && speed == "high-speed" {
            eprintln!(
                "Jetlink recognized App is using USB2; real-time throughput is not guaranteed"
            );
        }
        Ok(())
    } else {
        Err(Error::Contract(
            "unsupported USB speed; use USB3 data cable",
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn role_admission_never_substitutes_power_for_present_data_role() {
        let root = tempfile::tempdir().unwrap();
        let data = root.path().join("data");
        let power = root.path().join("power");
        fs::write(&power, "Source attached (default)").unwrap();
        assert!(attached(Mode::Auto, &data, &power));
        assert!(!attached(Mode::Ios, &data, &power));
        fs::write(&data, "dfp").unwrap();
        assert!(!attached(Mode::Auto, &data, &power));
        assert!(attached(Mode::Usb, &data, &power));
        fs::write(&data, "ufp").unwrap();
        assert!(attached(Mode::Ios, &data, &power));
    }
    #[test]
    fn high_speed_requires_source_phone_or_mac_admission() {
        let phone = serde_json::json!({"protocol":3,"backend":"ort","device":"coreml-Apple A18"});
        let jetson = serde_json::json!({"protocol":3,"backend":"trt","device":"NVIDIA Orin"});
        assert!(admit("high-speed", Mode::Auto, &phone, true).is_ok());
        assert!(admit("high-speed", Mode::Auto, &jetson, false).is_err());
        assert!(admit("super-speed", Mode::Auto, &jetson, false).is_ok());
        assert!(admit("super-speed", Mode::Auto, &phone, false).is_err());
        assert!(admit("high-speed", Mode::Usb, &phone, false).is_err());
        assert!(admit("full-speed", Mode::Android, &phone, false).is_err());
    }
    #[test]
    fn device_role_settles_spaces_caps_and_resets_only_after_an_unplug() {
        assert!(host_powered(Some("dfp"), Some("sink")));
        assert!(!host_powered(Some("ufp"), Some("sink")));
        assert!(!host_powered(Some("dfp"), Some("source")));
        assert!(!host_powered(None, Some("sink")));
        let mut role = DeviceRole::default();
        let mut step = |now: f64, data: &str, needed: bool| {
            role.step(now, Some(data), data == "dfp", || needed, || now)
        };
        assert_eq!(step(0.0, "dfp", false), None);
        assert_eq!(step(9.5, "dfp", false), None);
        assert_eq!(step(10.0, "dfp", false), Some(10.0));
        // the swap empties the port for 10-20 s: not a new cable
        assert_eq!(step(11.0, "none", false), None);
        assert_eq!(step(30.0, "dfp", false), None);
        assert_eq!(step(40.0, "dfp", false), Some(40.0));
        assert_eq!(step(70.0, "dfp", false), Some(70.0));
        assert_eq!(step(100.0, "dfp", false), None);
        assert_eq!(step(101.0, "ufp", false), None);
        assert_eq!(step(102.0, "none", false), None);
        assert_eq!(step(132.0, "none", false), None);
        assert_eq!(step(133.0, "dfp", false), None);
        // an eGPU or a hub was seen: never on this cable
        assert_eq!(step(135.0, "dfp", true), None);
        assert_eq!(step(200.0, "dfp", false), None);
        assert_eq!(step(201.0, "none", false), None);
        assert_eq!(step(231.0, "none", false), None);
        assert_eq!(step(232.0, "dfp", false), None);
        assert_eq!(step(242.0, "dfp", false), Some(242.0));
    }
    #[test]
    fn only_an_egpu_or_a_hub_on_the_jetlink_controller_keeps_the_host_role() {
        let root = tempfile::tempdir().unwrap();
        let usb = root.path().join("usb");
        fs::create_dir(&usb).unwrap();
        let device = |controller: &str, name: &str, files: &[(&str, &str)]| {
            let path = root.path().join(controller).join(name);
            fs::create_dir_all(&path).unwrap();
            for (file, value) in files {
                fs::write(path.join(file), value).unwrap();
            }
            std::os::unix::fs::symlink(&path, usb.join(name)).unwrap();
        };
        device("a800000.dwc3", "usb1", &[("bDeviceClass", "09\n")]);
        device("a800000.dwc3", "1-1", &[("bDeviceClass", "09\n")]);
        device("a600000.dwc3", "usb3", &[("bDeviceClass", "09\n")]);
        device("a600000.dwc3", "3-1", &[("bDeviceClass", "00\n")]);
        assert!(!host_needed(&usb));
        assert!(host_needed(&root.path().join("missing")));
        device("a600000.dwc3", "3-2", &[("bDeviceClass", "09\n")]);
        assert!(host_needed(&usb));
        fs::remove_file(usb.join("3-2")).unwrap();
        device(
            "a600000.dwc3",
            "3-3",
            &[("idVendor", "add1\n"), ("idProduct", "0001\n")],
        );
        assert!(host_needed(&usb));
    }
    #[test]
    fn the_root_helper_checks_the_roles_again_before_writing_ufp() {
        let root = tempfile::tempdir().unwrap();
        let [data, power, mode, usb] =
            ["dr", "pr", "mode", "usb"].map(|name| root.path().join(name));
        fs::create_dir(&usb).unwrap();
        fs::write(&mode, "dfp\n").unwrap();
        fs::write(&power, "sink\n").unwrap();
        fs::write(&data, "none\n").unwrap();
        assert!(!request_device_role(&data, &power, &mode, &usb).unwrap());
        assert_eq!(fs::read_to_string(&mode).unwrap(), "dfp\n");
        fs::write(&data, "dfp\n").unwrap();
        assert!(request_device_role(&data, &power, &mode, &usb).unwrap());
        assert_eq!(fs::read_to_string(&mode).unwrap(), "ufp\n");
    }
}
