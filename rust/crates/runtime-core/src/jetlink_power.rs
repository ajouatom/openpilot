//! Carrot tools/jetlink/usb_power.py: root-only USB input-current guard.
//! Never changes USB roles and never restores draw; the kernel clears the
//! forced vote at reboot.
use std::{fs, io, path::Path};

pub const VOTER: &str = "/sys/kernel/debug/pmic-votable/USB_ICL";
pub const POWER_ROLE: &str = "/sys/class/usbpd/usbpd0/current_pr";
pub const SUPPLY_VOLTAGE_MV: &str = "/sys/class/hwmon/hwmon1/in1_input";
/// Minimum OBD-C supply voltage (mV) that proves independent vehicle 12V power
/// is present, safely above 5V USB bench power.
pub const MIN_CAR_VOLTAGE_MV: u32 = 9_000;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Cut {
    Applied,
    /// The port was attached without confirmed vehicle 12V power; nothing was written.
    Deferred,
}

fn read(path: &Path) -> io::Result<String> {
    Ok(fs::read_to_string(path)?.trim().to_owned())
}

pub fn read_voltage_mv(path: &Path) -> Option<u32> {
    fs::read_to_string(path).ok()?.trim().parse().ok()
}

pub fn has_car_supply(voltage_mv: Option<u32>) -> bool {
    voltage_mv.is_some_and(|mv| mv >= MIN_CAR_VOLTAGE_MV)
}

fn safe_to_cut(role: &Path, supply_voltage: Option<&Path>) -> io::Result<bool> {
    if supply_voltage
        .and_then(read_voltage_mv)
        .is_some_and(|mv| mv >= MIN_CAR_VOLTAGE_MV)
    {
        return Ok(true);
    }
    Ok(read(role)? == "none")
}

/// Zero the USB input-current vote only while the port is empty, re-checking
/// around every write because process startup can overlap an attachment.
pub fn cut_input(role: &Path, voter: &Path) -> io::Result<Cut> {
    cut_input_with_supply(role, None, voter)
}

/// Zero the USB input-current vote while either the aux USB-C port is empty or
/// independent OBD-C 12V vehicle power is confirmed, re-checking around writes.
pub fn cut_input_with_supply(
    role: &Path,
    supply_voltage: Option<&Path>,
    voter: &Path,
) -> io::Result<Cut> {
    let safe = || safe_to_cut(role, supply_voltage);
    if !safe()? {
        return Ok(Cut::Deferred);
    }
    let active = voter.join("force_active");
    let value = voter.join("force_val");
    let forced = read(&active)?;
    if forced == "1" && read(&value)? != "0" {
        return Err(io::Error::other(
            "USB_ICL has an existing nonzero forced vote",
        ));
    }
    if forced != "0" && forced != "1" {
        return Err(io::Error::other("unknown USB_ICL force_active value"));
    }
    if !value.is_file() {
        return Err(io::Error::other("USB_ICL force_val is missing"));
    }
    if !safe()? {
        return Ok(Cut::Deferred);
    }
    fs::write(&value, b"0\n")?;
    if !safe()? {
        return Ok(Cut::Deferred);
    }
    fs::write(&active, b"1\n")?;
    if read(&active)? != "1" || read(&value)? != "0" {
        return Err(io::Error::other(
            "USB_ICL zero-current vote did not read back",
        ));
    }
    Ok(Cut::Applied)
}

/// Carrot UsbInputPower: once the port has been empty or vehicle 12V supply has
/// been steady for 1.5 s, cut input current one time; never undo on retry, mode
/// change or exit.
#[derive(Default, Debug)]
pub struct InputPower {
    empty_since: Option<f64>,
    pub finished: bool,
}

impl InputPower {
    pub const EMPTY_SECONDS: f64 = 1.5;

    /// `cut` returns Ok(true) when applied, Ok(false) when deferred.
    pub fn step(
        &mut self,
        now: f64,
        power_role: Option<&str>,
        cut: impl FnOnce() -> io::Result<bool>,
    ) {
        self.step_with_supply(now, power_role, None, cut);
    }

    /// Like `step`, but also allows cutting an already-attached aux USB-C port
    /// when OBD-C vehicle 12V supply (`supply_voltage_mv >= MIN_CAR_VOLTAGE_MV`)
    /// is steady for `EMPTY_SECONDS`.
    pub fn step_with_supply(
        &mut self,
        now: f64,
        power_role: Option<&str>,
        supply_voltage_mv: Option<u32>,
        cut: impl FnOnce() -> io::Result<bool>,
    ) {
        if self.finished {
            return;
        }
        if power_role != Some("none") && !has_car_supply(supply_voltage_mv) {
            self.empty_since = None;
            return;
        }
        let since = *self.empty_since.get_or_insert(now);
        if now - since < Self::EMPTY_SECONDS {
            return;
        }
        match cut() {
            Ok(false) => {
                self.empty_since = None;
                return;
            }
            Ok(true) => eprintln!("Jetlink USB power: zero input-current vote verified; retained until reboot"),
            Err(error) => eprintln!(
                "Jetlink USB power: could not verify protection; no automatic retry until daemon restart: {error}"
            ),
        }
        self.finished = true;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cuts_only_on_an_empty_port_and_reads_back() {
        let root = tempfile::tempdir().unwrap();
        let role = root.path().join("role");
        let voter = root.path().join("voter");
        fs::create_dir(&voter).unwrap();
        fs::write(voter.join("force_active"), "0\n").unwrap();
        fs::write(voter.join("force_val"), "500000\n").unwrap();
        fs::write(&role, "sink\n").unwrap();
        assert_eq!(cut_input(&role, &voter).unwrap(), Cut::Deferred);
        fs::write(&role, "none\n").unwrap();
        assert_eq!(cut_input(&role, &voter).unwrap(), Cut::Applied);
        assert_eq!(
            fs::read_to_string(voter.join("force_active")).unwrap(),
            "1\n"
        );
    }

    #[test]
    fn cuts_attached_port_when_car_12v_present_and_defers_on_5v() {
        let root = tempfile::tempdir().unwrap();
        let role = root.path().join("role");
        let voltage = root.path().join("in1_input");
        let voter = root.path().join("voter");
        fs::create_dir(&voter).unwrap();
        fs::write(voter.join("force_active"), "0\n").unwrap();
        fs::write(voter.join("force_val"), "500000\n").unwrap();
        fs::write(&role, "sink\n").unwrap();

        // Missing or 5V bench supply must stay deferred when aux USB is attached.
        assert_eq!(
            cut_input_with_supply(&role, Some(&voltage), &voter).unwrap(),
            Cut::Deferred
        );
        fs::write(&voltage, "0\n").unwrap();
        assert_eq!(
            cut_input_with_supply(&role, Some(&voltage), &voter).unwrap(),
            Cut::Deferred
        );
        fs::write(&voltage, "5000\n").unwrap();
        assert_eq!(
            cut_input_with_supply(&role, Some(&voltage), &voter).unwrap(),
            Cut::Deferred
        );
        assert_eq!(
            fs::read_to_string(voter.join("force_active")).unwrap(),
            "0\n"
        );

        // Confirmed car 12V supply cuts even while the tablet stays attached.
        fs::write(&voltage, "12800\n").unwrap();
        assert_eq!(
            cut_input_with_supply(&role, Some(&voltage), &voter).unwrap(),
            Cut::Applied
        );
        assert_eq!(
            fs::read_to_string(voter.join("force_active")).unwrap(),
            "1\n"
        );
        assert_eq!(fs::read_to_string(voter.join("force_val")).unwrap(), "0\n");
    }

    #[test]
    fn debounces_and_finishes_once() {
        let mut power = InputPower::default();
        let mut calls = 0;
        power.step(0.0, Some("none"), || unreachable!());
        power.step(1.0, Some("sink"), || unreachable!());
        power.step(2.0, Some("none"), || unreachable!());
        power.step(3.6, Some("none"), || {
            calls += 1;
            Ok(true)
        });
        power.step(9.0, Some("none"), || unreachable!());
        assert_eq!(calls, 1);
        assert!(power.finished);
    }

    #[test]
    fn debounces_car_supply_when_port_attached() {
        let mut power = InputPower::default();
        let mut calls = 0;
        power.step_with_supply(0.0, Some("sink"), Some(5_000), || unreachable!());
        power.step_with_supply(2.0, Some("sink"), Some(5_000), || unreachable!());
        power.step_with_supply(3.0, Some("sink"), Some(12_800), || unreachable!());
        power.step_with_supply(4.0, Some("sink"), Some(12_800), || unreachable!());
        power.step_with_supply(4.6, Some("sink"), Some(12_800), || {
            calls += 1;
            Ok(true)
        });
        power.step_with_supply(8.0, Some("sink"), Some(12_800), || unreachable!());
        assert_eq!(calls, 1);
        assert!(power.finished);
    }
}
