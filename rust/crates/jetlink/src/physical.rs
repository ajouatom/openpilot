//! Physical cable admission and negotiated speed policy from the pinned daemon.
use crate::{mobile::config::Mode, peer, Error};
use openpilot_runtime_core::jetlink_power::POWER_ROLE;
use serde_json::Value;
use std::{fs, io, os::unix::fs::MetadataExt, path::Path};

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

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Host {
    /// The peer supplies power but the comma owns the data bus.
    Powered,
    /// The C4 is charging a directly attached Samsung phone. Bind the
    /// settling interval and helper request to this enumeration in sysfs.
    Samsung { inode: u64, devnum: u8 },
}

fn direct_phone(usb: &Path) -> Option<Host> {
    let mut phone = None;
    for entry in fs::read_dir(usb).ok()? {
        let entry = entry.ok()?;
        let name = entry.file_name();
        let name = name.to_str()?;
        if !name.contains('-') || name.contains(':') {
            continue; // root hub or interface
        }
        let path = fs::canonicalize(entry.path()).ok()?;
        if !path.components().any(|c| c.as_os_str() == "a600000.dwc3") {
            continue;
        }
        // A dotted port is downstream of a hub. Never displace an
        // accessory, even if a phone is also visible on the controller.
        if phone.is_some()
            || name.contains('.')
            || u8::from_str_radix(&role(&path.join("bDeviceClass"))?, 16).ok()? == 9
            || role(&path.join("idVendor"))? != "04e8"
            || role(&path.join("idProduct"))? != "6860"
            || role(&path.join("product"))? != "SAMSUNG_Android"
        {
            return None;
        }
        phone = Some(Host::Samsung {
            inode: path.metadata().ok()?.ino(),
            devnum: role(&path.join("devnum"))?.parse().ok()?,
        });
    }
    phone
}

pub fn swap_target(root: &Path, data: Option<&str>, power: Option<&str>) -> Option<Host> {
    match (data, power) {
        // An eGPU box that powers the comma looks the same until it enumerates,
        // and it needs the host role: never swap where one has been used.
        (Some("dfp"), Some("sink")) => {
            (role(&root.join("data/params/d/UsbGpuHardwareSeen")).as_deref() != Some("1"))
                .then_some(Host::Powered)
        }
        (Some("dfp"), Some("source")) => {
            let model = fs::read_to_string(root.join("sys/firmware/devicetree/base/model")).ok()?;
            let road = root.join("data/params/d");
            if model.trim_end_matches('\0') != "comma mici"
                || role(&road.join("IsOffroad"))? != "1"
                || role(&road.join("IsOnroad"))? != "0"
                || role(&road.join("IsEngaged"))? != "0"
            {
                return None;
            }
            direct_phone(&root.join(USB_DEVICES.trim_start_matches('/')))
        }
        _ => None,
    }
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

/// What the log keeps of the Jetlink port: its roles and what enumerated on it.
pub fn port(root: &Path) -> String {
    let path = |absolute: &str| root.join(absolute.trim_start_matches('/'));
    let word = |absolute: &str| role(&path(absolute)).unwrap_or_else(|| "?".into());
    let mut devices: Vec<String> = fs::read_dir(path(USB_DEVICES))
        .into_iter()
        .flatten()
        .flatten()
        .map(|entry| entry.path())
        .filter(|path| {
            fs::canonicalize(path).is_ok_and(|real| real.to_string_lossy().contains("a600000.dwc3"))
        })
        .filter_map(|path| {
            let name = path.file_name()?.to_str()?;
            (name.contains('-') && !name.contains(':')).then_some(())?;
            Some(format!(
                "{}:{}",
                role(&path.join("idVendor"))?,
                role(&path.join("idProduct"))?
            ))
        })
        .collect();
    devices.sort();
    format!(
        "data={} power={} devices=[{}]",
        word(DATA_ROLE),
        word(POWER_ROLE),
        devices.join(" ")
    )
}

/// Wait for one stable target while a dock or eGPU enumerates. A swap can
/// leave the port empty for 10-20 s, so a brief gap cannot clear the retry
/// budget. A confirmed Jetlink session or a long unplug rearms it.
#[derive(Default, Debug)]
pub struct DeviceRole {
    host_since: Option<(Host, f64)>,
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

    pub fn connected(&mut self) {
        *self = Self::default();
    }

    pub fn step<T>(
        &mut self,
        now: f64,
        data_role: Option<&str>,
        target: Option<Host>,
        host_needed: impl FnOnce() -> bool,
        request: impl FnOnce(Host) -> T,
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
        let Some(target) = target else {
            self.host_since = None;
            return None;
        };
        self.host_needed = self.host_needed || host_needed();
        if self.host_needed {
            return None;
        }
        let (previous, since) = *self.host_since.get_or_insert((target, now));
        if previous != target {
            self.host_since = Some((target, now));
            return None;
        }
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
        Some(request(target))
    }
}

/// Root helper: the port can change while it starts, so check again before
/// writing. Ok(false) when nothing was written.
pub fn request_device_role(root: &Path, expected: Host) -> io::Result<bool> {
    let path = |absolute: &str| root.join(absolute.trim_start_matches('/'));
    if host_needed(&path(USB_DEVICES)) {
        return Ok(false);
    }
    let data = role(&path(DATA_ROLE));
    let power = role(&path(POWER_ROLE));
    if swap_target(root, data.as_deref(), power.as_deref()) != Some(expected) {
        return Ok(false);
    }
    match expected {
        Host::Powered => fs::write(path(ROLE_MODE), b"ufp\n")?,
        // Ask for a USB PD data-role swap only. Writing mode here would
        // force a disconnect and change which end powers the phone.
        Host::Samsung { .. } => {
            fs::write(path(ROLE_MODE).with_file_name("data_role"), b"device\n")?
        }
    }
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
    fn failed_swaps_are_paced_and_short_disconnects_do_not_reset_the_cap() {
        let dir = tempfile::tempdir().unwrap();
        let target = |d, p| swap_target(dir.path(), d, p);
        assert_eq!(target(Some("dfp"), Some("sink")), Some(Host::Powered));
        assert_eq!(target(Some("ufp"), Some("sink")), None);
        assert_eq!(target(Some("dfp"), Some("source")), None);
        assert_eq!(target(None, Some("sink")), None);
        // An eGPU was used on this comma: a powering partner stays the device.
        write(dir.path(), "data/params/d/UsbGpuHardwareSeen", "1");
        assert_eq!(target(Some("dfp"), Some("sink")), None);
        write(dir.path(), "data/params/d/UsbGpuHardwareSeen", "0");
        let mut role = DeviceRole::default();
        let mut step = |now: f64, data: &str, needed: bool| {
            role.step(
                now,
                Some(data),
                swap_target(dir.path(), Some(data), Some("sink")),
                || needed,
                |_| now,
            )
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
    fn write(root: &Path, name: &str, value: &str) {
        let file = root.join(name.trim_start_matches('/'));
        fs::create_dir_all(file.parent().unwrap()).unwrap();
        fs::write(file, value).unwrap();
    }

    fn phone_port() -> tempfile::TempDir {
        let dir = tempfile::tempdir().unwrap();
        let root = dir.path();
        write(root, DATA_ROLE, "dfp\n");
        write(root, POWER_ROLE, "source\n");
        write(root, ROLE_MODE, "dfp\n");
        write(
            root,
            "sys/class/dual_role_usb/otg_default/data_role",
            "host\n",
        );
        write(root, "sys/firmware/devicetree/base/model", "comma mici\0");
        write(root, "data/params/d/IsOffroad", "1");
        write(root, "data/params/d/IsOnroad", "0");
        write(root, "data/params/d/IsEngaged", "0");
        let phone = root.join("a600000.dwc3/usb4/4-1");
        write(&phone, "devnum", "2\n");
        write(&phone, "bDeviceClass", "00\n");
        write(&phone, "idVendor", "04e8\n");
        write(&phone, "idProduct", "6860\n");
        write(&phone, "product", "SAMSUNG_Android\n");
        let usb = root.join("sys/bus/usb/devices");
        fs::create_dir_all(&usb).unwrap();
        std::os::unix::fs::symlink(&phone, usb.join("4-1")).unwrap();
        std::os::unix::fs::symlink(&phone, usb.join("4-1:1.0")).unwrap();
        dir
    }

    #[test]
    fn charging_a_direct_samsung_requests_only_data_and_rearms_after_ready() {
        let dir = phone_port();
        let root = dir.path();
        let usb = root.join("sys/bus/usb/devices");
        let mut role = DeviceRole::default();
        let target = swap_target(root, Some("dfp"), Some("source")).unwrap();
        assert!(matches!(target, Host::Samsung { .. }));
        assert_eq!(port(root), "data=dfp power=source devices=[04e8:6860]");
        let step = |role: &mut DeviceRole, now, host| {
            role.step(
                now,
                Some("dfp"),
                Some(host),
                || host_needed(&usb),
                |expected| request_device_role(root, expected).unwrap(),
            )
        };
        assert_eq!(step(&mut role, 0., Host::Powered), None);
        assert_eq!(step(&mut role, 9., target), None);
        assert_eq!(step(&mut role, 10., target), None);
        assert_eq!(step(&mut role, 19., target), Some(true));
        assert_eq!(
            fs::read_to_string(root.join("sys/class/dual_role_usb/otg_default/data_role")).unwrap(),
            "device\n"
        );
        assert_eq!(
            fs::read_to_string(root.join("sys/class/dual_role_usb/otg_default/mode")).unwrap(),
            "dfp\n"
        );
        assert_eq!(step(&mut role, 20., target), None);
        role.connected();
        assert_eq!(step(&mut role, 23., target), None);
        assert_eq!(step(&mut role, 33., target), Some(true));
        assert_eq!(swap_target(root, Some("ufp"), Some("source")), None);
    }

    #[test]
    fn swapping_phones_restarts_settling_without_spending_a_retry() {
        let dir = phone_port();
        let root = dir.path();
        let mut role = DeviceRole::default();
        let mut step = |now| {
            let phone = swap_target(root, Some("dfp"), Some("source"));
            role.step(now, Some("dfp"), phone, || false, |target| target)
        };
        assert_eq!(step(0.), None);
        write(root, "a600000.dwc3/usb4/4-1/devnum", "3");
        assert_eq!(step(10.), None);
        assert_eq!(step(19.5), None);
        assert!(matches!(step(20.), Some(Host::Samsung { devnum: 3, .. })));
    }

    #[test]
    fn root_rejects_changed_roles_phone_replacement_or_unsafe_state() {
        for (file, replacement) in [
            (DATA_ROLE, "ufp"),
            (POWER_ROLE, "sink"),
            ("data/params/d/IsOffroad", "0"),
            ("data/params/d/IsOnroad", "1"),
            ("data/params/d/IsEngaged", "1"),
            ("sys/firmware/devicetree/base/model", "comma tici\0"),
            ("a600000.dwc3/usb4/4-1/devnum", "3"),
            ("a600000.dwc3/usb4/4-1/product", "other"),
            ("a600000.dwc3/usb4/4-1/idVendor", "1234"),
            ("a600000.dwc3/usb4/4-1/idProduct", "0001"),
            ("a600000.dwc3/usb4/4-1/bDeviceClass", "09"),
        ] {
            let dir = phone_port();
            let root = dir.path();
            let expected = swap_target(root, Some("dfp"), Some("source")).unwrap();
            write(root, file, replacement);
            assert!(!request_device_role(root, expected).unwrap(), "{file}");
        }
        let dir = phone_port();
        let root = dir.path();
        let expected = swap_target(root, Some("dfp"), Some("source")).unwrap();
        assert!(!request_device_role(root, Host::Powered).unwrap());
        let phone = root.join("a600000.dwc3/usb4/4-1");
        fs::rename(&phone, phone.with_file_name("old")).unwrap();
        assert!(!request_device_role(root, expected).unwrap());
        fs::create_dir(&phone).unwrap();
        for file in ["product", "idVendor", "idProduct", "bDeviceClass", "devnum"] {
            fs::copy(phone.with_file_name("old").join(file), phone.join(file)).unwrap();
        }
        assert_ne!(
            swap_target(root, Some("dfp"), Some("source")).unwrap(),
            expected
        );
        assert!(!request_device_role(root, expected).unwrap());
        fs::remove_file(root.join("data/params/d/IsEngaged")).unwrap();
        assert_eq!(swap_target(root, Some("dfp"), Some("source")), None);
    }

    #[test]
    fn never_take_a_phone_on_another_controller_or_behind_a_hub() {
        let dir = phone_port();
        let root = dir.path();
        let usb = root.join("sys/bus/usb/devices");
        let other = root.join("a800000.dwc3/usb1/1-1");
        write(&other, "bDeviceClass", "09");
        std::os::unix::fs::symlink(&other, usb.join("1-1")).unwrap();
        let expected = swap_target(root, Some("dfp"), Some("source")).unwrap();
        assert!(request_device_role(root, expected).unwrap());
        let extra = root.join("a600000.dwc3/usb3/3-1");
        write(&extra, "bDeviceClass", "00");
        std::os::unix::fs::symlink(&extra, usb.join("3-1")).unwrap();
        assert!(!request_device_role(root, expected).unwrap());
        fs::remove_file(usb.join("3-1")).unwrap();
        fs::rename(usb.join("4-1"), usb.join("4-1.2")).unwrap();
        assert!(!request_device_role(root, expected).unwrap());
        fs::remove_file(usb.join("4-1.2")).unwrap();
        fs::rename(
            root.join("a600000.dwc3/usb4/4-1"),
            root.join("a800000.dwc3/usb1/1-2"),
        )
        .unwrap();
        std::os::unix::fs::symlink(root.join("a800000.dwc3/usb1/1-2"), usb.join("1-2")).unwrap();
        assert_eq!(swap_target(root, Some("dfp"), Some("source")), None);
    }

    #[test]
    fn the_root_helper_checks_the_roles_again_before_writing_ufp() {
        let dir = tempfile::tempdir().unwrap();
        let root = dir.path();
        fs::create_dir_all(root.join("sys/bus/usb/devices")).unwrap();
        write(root, ROLE_MODE, "dfp\n");
        write(root, POWER_ROLE, "sink\n");
        write(root, DATA_ROLE, "none\n");
        let mode = root.join(ROLE_MODE.trim_start_matches('/'));
        assert!(!request_device_role(root, Host::Powered).unwrap());
        assert_eq!(fs::read_to_string(&mode).unwrap(), "dfp\n");
        write(root, DATA_ROLE, "dfp\n");
        assert!(request_device_role(root, Host::Powered).unwrap());
        assert_eq!(fs::read_to_string(&mode).unwrap(), "ufp\n");
    }
}
