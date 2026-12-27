//! Startup-only fallback for a C3 DOS that still enumerates but cannot answer
//! USB reads. A reset comes first; DFU follows only once, only for that serial
//! and MCU, and only when images to restore are present.
use crate::supervisor::{Backend, Fault, Log};

const RESET_AFTER: u8 = 3;
const DFU_AFTER: u8 = 5;

#[derive(Default)]
pub struct DosRecovery {
    serial: Option<String>,
    failures: u8,
    target: Option<String>,
    attempted: bool,
}

impl DosRecovery {
    /// DFU was requested for one device. Until it is back, the generic
    /// missing-device and DFU paths must not touch it.
    pub fn targeted(&self) -> bool {
        self.target.is_some()
    }

    pub fn clear_failures(&mut self) {
        self.serial = None;
        self.failures = 0;
    }

    /// A setup attempt failed before the first successful start.
    pub fn failed<B: Backend>(&mut self, backend: &mut B) -> Result<(), Fault> {
        if self.targeted() {
            return backend.sleep(1);
        }
        if !backend.dos_eligible()? {
            self.clear_failures();
            return Ok(());
        }
        // An independent read. A missing, ambiguous, busy or answering device
        // is no proof of a bad application.
        let Some(serial) = backend.unresponsive_dos()? else {
            self.clear_failures();
            return Ok(());
        };
        if serial.len() != 24
            || !serial.bytes().all(|byte| byte.is_ascii_hexdigit())
            || !backend.dos_eligible()?
        {
            self.clear_failures();
            return Ok(());
        }
        if self.serial.as_ref() != Some(&serial) {
            self.clear_failures();
        }
        self.failures += 1;
        backend.log(Log::Warning(format!(
            "C3 DOS {serial} USB reads failed, confirmed {}/{DFU_AFTER}",
            self.failures
        )))?;
        self.serial = Some(serial.clone());
        if self.failures == RESET_AFTER {
            backend.log(Log::Warning(
                "Resetting unresponsive C3 DOS before considering DFU".into(),
            ))?;
            backend.reset_internal()?;
            return backend.sleep(3);
        }
        if self.failures < DFU_AFTER {
            return backend.sleep(1);
        }
        let expected = backend.dos_dfu_serial(&serial)?;
        if expected.is_none() || !backend.dfu_list()?.is_empty() || !backend.dos_eligible()? {
            self.clear_failures();
            return Ok(());
        }
        self.target = expected;
        backend.log(Log::Warning(format!(
            "C3 DOS {serial} still unresponsive after reset, requesting DFU"
        )))?;
        backend.recover_internal()?;
        backend.sleep(3)
    }

    /// A failed or mismatched DFU never falls through to the generic loop.
    pub fn recover<B: Backend>(
        &mut self,
        backend: &mut B,
        found: &[Option<String>],
    ) -> Result<(), Fault> {
        let Some(target) = self.target.clone() else {
            return Ok(());
        };
        if self.attempted || !backend.dos_eligible()? {
            return Ok(());
        }
        if found != [Some(target.clone())] || !backend.dfu_is_f4(&target)? {
            return backend.log(Log::Error("Refusing C3 recovery: unexpected DFU device"));
        }
        if !backend.dos_eligible()? {
            return Ok(());
        }
        self.attempted = true;
        backend.log(Log::Warning("Restoring C3 DOS bootstub via DFU".into()))?;
        backend.dfu_recover(Some(&target))?;
        // The normal flash path installs and verifies the application.
        backend.log(Log::Info(
            "C3 DOS bootstub restored, waiting for application flash".into(),
        ))
    }
}

/// Never erase flash without a bootstub and an application from one build.
pub fn check_f4_images(boot: &[u8], app: &[u8]) -> Result<(), Fault> {
    let version = |image: &[u8]| {
        image
            .windows(17)
            .find(|text| {
                text.starts_with(b"DEV-")
                    && text[16] == b'-'
                    && text[4..16].iter().all(u8::is_ascii_hexdigit)
            })
            .map(<[u8]>::to_vec)
    };
    let word = |image: &[u8]| {
        image
            .first_chunk::<4>()
            .map(|bytes| u32::from_le_bytes(*bytes))
    };
    let valid = (8..=0x4000).contains(&boot.len())
        && word(boot) == Some(0x2001_fffc)
        && app.len() > 136
        && word(app) == u32::try_from(app.len() - 128).ok()
        && app[app.len() - 136..app.len() - 132] == *b"VERS"
        && version(boot).is_some()
        && version(boot) == version(app);
    if valid {
        Ok(())
    } else {
        Err(Fault::Other(
            "C3 recovery requires matching F4 bootstub and application".into(),
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn shipped_images_belong_together() {
        let folder =
            std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../../panda/board/obj");
        let read = |name: &str| std::fs::read(folder.join(name)).unwrap();
        let boot = read("bootstub.panda.bin");
        for app in ["panda.bin.signed", "panda_tesla_wake.bin.signed"] {
            check_f4_images(&boot, &read(app)).unwrap();
        }
        assert!(
            check_f4_images(&read("bootstub.panda_h7.bin"), &read("panda.bin.signed")).is_err()
        );
        assert!(check_f4_images(&[], &read("panda.bin.signed")).is_err());
    }
}

#[cfg(test)]
mod policy {
    use super::*;
    use crate::{
        health::Health,
        supervisor::{Panda, Supervisor},
    };

    struct Never;
    impl Panda for Never {
        fn bootstub(&self) -> bool {
            unreachable!()
        }
        fn is_internal(&mut self) -> Result<bool, Fault> {
            unreachable!()
        }
        fn get_type(&mut self) -> Result<Vec<u8>, Fault> {
            unreachable!()
        }
        fn serial(&mut self) -> Result<String, Fault> {
            unreachable!()
        }
        fn version(&mut self) -> Result<String, Fault> {
            unreachable!()
        }
        fn signature(&mut self) -> Result<Vec<u8>, Fault> {
            unreachable!()
        }
        fn flash(&mut self) -> Result<(), Fault> {
            unreachable!()
        }
        fn recover(&mut self, _: bool) -> Result<(), Fault> {
            unreachable!()
        }
        fn health(&mut self) -> Result<Health, Fault> {
            unreachable!()
        }
        fn reset(&mut self) -> Result<(), Fault> {
            unreachable!()
        }
        fn close(&mut self) -> Result<(), Fault> {
            unreachable!()
        }
    }

    const SERIAL: &str = "001122330000112233440000";

    struct Rig {
        eligible: bool,
        silent: bool,
        dfu: Vec<Option<String>>,
        f4: bool,
        calls: Vec<&'static str>,
    }
    impl Backend for Rig {
        type Device = Never;
        fn log(&mut self, _: Log) -> Result<(), Fault> {
            Ok(())
        }
        fn remove_signatures(&mut self) -> Result<(), Fault> {
            Ok(())
        }
        fn reset_internal(&mut self) -> Result<(), Fault> {
            self.calls.push("reset");
            Ok(())
        }
        fn recover_internal(&mut self) -> Result<(), Fault> {
            self.calls.push("dfu");
            self.dfu = vec![Some("TARGET".into())];
            Ok(())
        }
        fn sleep(&mut self, _: u64) -> Result<(), Fault> {
            Ok(())
        }
        fn dfu_list(&mut self) -> Result<Vec<Option<String>>, Fault> {
            Ok(self.dfu.clone())
        }
        fn dfu_recover(&mut self, _: Option<&str>) -> Result<(), Fault> {
            self.calls.push("write");
            Ok(())
        }
        fn panda_list(&mut self) -> Result<Vec<String>, Fault> {
            Ok(vec![SERIAL.into()])
        }
        fn connect(&mut self, _: &str) -> Result<Never, Fault> {
            Err(Fault::Other("timeout".into()))
        }
        fn expected_signature(&mut self, _: &mut Never) -> Result<Vec<u8>, Fault> {
            unreachable!()
        }
        fn has_internal(&mut self) -> Result<bool, Fault> {
            Ok(true)
        }
        fn put_signatures(&mut self, _: &[u8]) -> Result<(), Fault> {
            unreachable!()
        }
        fn put_bool(&mut self, _: &str) -> Result<(), Fault> {
            unreachable!()
        }
        fn run_child(&mut self, _: &[String]) -> Result<(), Fault> {
            unreachable!()
        }
        fn dos_eligible(&mut self) -> Result<bool, Fault> {
            Ok(self.eligible)
        }
        fn unresponsive_dos(&mut self) -> Result<Option<String>, Fault> {
            Ok(self.silent.then(|| SERIAL.into()))
        }
        fn dos_dfu_serial(&mut self, _: &str) -> Result<Option<String>, Fault> {
            Ok(Some("TARGET".into()))
        }
        fn dfu_is_f4(&mut self, _: &str) -> Result<bool, Fault> {
            Ok(self.f4)
        }
    }

    fn drive(eligible: bool, silent: bool, f4: bool) -> Vec<&'static str> {
        let mut rig = Rig {
            eligible,
            silent,
            dfu: Vec::new(),
            f4,
            calls: Vec::new(),
        };
        let mut supervisor = Supervisor::default();
        for _ in 0..12 {
            supervisor.step(&mut rig).unwrap();
        }
        rig.calls
    }

    #[test]
    fn resets_first_and_writes_once() {
        assert_eq!(drive(true, true, true), ["reset", "dfu", "write"]);
    }

    #[test]
    fn leaves_other_devices_alone() {
        assert_eq!(drive(false, true, true), [""; 0]);
        assert_eq!(drive(true, false, true), [""; 0]);
        assert_eq!(drive(true, true, false), ["reset", "dfu"]);
    }
}
