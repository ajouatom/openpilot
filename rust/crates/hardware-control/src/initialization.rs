use crate::{
    io_policy::{check_output, gpio_init, gpio_set, shell, strings, sudo_write},
    AmplifierAction, Command, Error, HardwareControl, Platform,
};

impl HardwareControl {
    pub fn set_power_save(
        &mut self,
        platform: &mut impl Platform,
        enabled: bool,
    ) -> Result<(), Error> {
        if self.model.is_none() {
            return Ok(());
        }
        if self.amplifier_enabled(platform)? {
            platform.amplifier(AmplifierAction::Shutdown(enabled))?;
            if !enabled {
                platform.amplifier(AmplifierAction::Initialize(
                    self.model.as_deref().unwrap_or(""),
                ))?;
            }
        }
        for core in 4..8 {
            sudo_write(
                platform,
                &format!("/sys/devices/system/cpu/cpu{core}/online"),
                if enabled { "0" } else { "1" },
            )?;
        }
        for policy in ["0", "4"] {
            if enabled && policy == "4" {
                continue;
            }
            sudo_write(
                platform,
                &format!("/sys/devices/system/cpu/cpufreq/policy{policy}/scaling_governor"),
                if enabled { "ondemand" } else { "performance" },
            )?;
            if !enabled {
                sudo_write(
                    platform,
                    &format!("/sys/devices/system/cpu/cpufreq/policy{policy}/scaling_max_freq"),
                    "1689600",
                )?;
            }
        }
        self.affine_irq(platform, 7, "kgsl-3d0")?;
        for action in [
            "a5",
            "cci",
            "cpas_camnoc",
            "cpas-cdm",
            "csid",
            "ife",
            "csid-lite",
            "ife-lite",
        ] {
            self.affine_irq(platform, 6, action)?;
        }
        Ok(())
    }

    pub fn initialize_hardware(&mut self, platform: &mut impl Platform) -> Result<(), Error> {
        if self.model.is_none() {
            return Ok(());
        }
        if self.amplifier_enabled(platform)? {
            platform.amplifier(AmplifierAction::Initialize(
                self.model.as_deref().unwrap_or(""),
            ))?;
        }
        shell(platform, "sudo chmod a+w /dev/kmsg")?;
        gpio_init(platform, 49, true)?;
        gpio_set(platform, 49, true)?;
        sudo_write(platform, "/proc/irq/default_smp_affinity", "f")?;
        self.affine_irq(platform, 1, "msm_vidc")?;
        self.affine_irq(platform, 1, "i2c_geni")?;
        // Not core 5: card has it, and it is off while the device is parked (carrot #617).
        self.affine_irq(platform, 2, "fts_ts")?;
        self.affine_irq(platform, 2, "msm_drm")?;
        for (name, value) in [
            ("min_pwrlevel", "1"),
            ("max_pwrlevel", "1"),
            ("force_bus_on", "1"),
            ("force_clk_on", "1"),
            ("force_rail_on", "1"),
            ("idle_timer", "1000"),
            ("devfreq/governor", "performance"),
            ("max_clock_mhz", "710"),
        ] {
            sudo_write(platform, &format!("/sys/class/kgsl/kgsl-3d0/{name}"), value)?;
        }
        for name in [
            "soc:qcom,cpubw",
            "soc:qcom,memlat-cpu0",
            "soc:qcom,memlat-cpu4",
        ] {
            sudo_write(
                platform,
                &format!("/sys/class/devfreq/{name}/governor"),
                "performance",
            )?;
        }
        sudo_write(platform, "/sys/kernel/debug/msm_vidc/clock_scaling", "N")?;
        sudo_write(
            platform,
            "/sys/kernel/debug/msm_vidc/disable_thermal_mitigation",
            "Y",
        )?;
        self.affine_irq(platform, 3, "spi_geni")?;
        match check_output(platform, &["pgrep", "-f", "spi0"]) {
            Ok(bytes) => {
                let pid =
                    String::from_utf8(bytes).map_err(|error| Error::Other(error.to_string()))?;
                let pid = pid.trim_matches(|c: char| {
                    c.is_whitespace() || ('\u{1c}'..='\u{1f}').contains(&c)
                });
                platform.command(&Command::Call(strings(&[
                    "sudo", "chrt", "-f", "-p", "1", pid,
                ])))?;
                platform.command(&Command::Call(strings(&[
                    "sudo", "taskset", "-pc", "3", pid,
                ])))?;
            }
            Err(error @ Error::Command { .. }) => platform.print(&error.to_string())?,
            Err(error) => return Err(error),
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::CommandOutput;

    /// Every interrupt is a line of /proc/interrupts, its action is ACTIONS at that number.
    const ACTIONS: [&str; 5] = ["msm_vidc", "i2c_geni", "fts_ts", "msm_drm", "spi_geni"];
    #[derive(Default)]
    struct Device(Vec<(String, String)>);
    impl Platform for Device {
        fn read(&mut self, path: &str) -> Result<String, Error> {
            if path == "/proc/interrupts" {
                return Ok((0..ACTIONS.len())
                    .map(|irq| format!(" {irq}: 1\n"))
                    .collect());
            }
            let irq: usize = path.split('/').nth(4).unwrap().parse().unwrap();
            Ok(ACTIONS[irq].into())
        }
        fn write(&mut self, path: &str, value: &str) -> Result<(), Error> {
            self.0.push((path.into(), value.into()));
            Ok(())
        }
        fn command(&mut self, _: &Command) -> Result<CommandOutput, Error> {
            Ok(CommandOutput {
                status: 0,
                stdout: Vec::new(),
            })
        }
        fn print(&mut self, _: &str) -> Result<(), Error> {
            Ok(())
        }
        fn sleep(&mut self, _: f64) -> Result<(), Error> {
            Ok(())
        }
        fn monotonic(&mut self) -> Result<f64, Error> {
            Ok(0.)
        }
        fn touch(&mut self, _: &str) -> Result<(), Error> {
            Ok(())
        }
        fn sync(&mut self) -> Result<(), Error> {
            Ok(())
        }
        fn c3x_lite(&mut self) -> Result<bool, Error> {
            Ok(false)
        }
        fn amplifier(&mut self, _: AmplifierAction<'_>) -> Result<bool, Error> {
            Ok(false)
        }
    }

    /// set_power_save switches cores 4 to 7 off.
    #[test]
    fn the_interrupts_of_the_whole_run_are_on_cores_that_stay_on() {
        let mut device = Device::default();
        let mut control = HardwareControl::board("mici");
        control.initialize_hardware(&mut device).unwrap();
        for (irq, core) in ["1", "1", "2", "2", "3"].into_iter().enumerate() {
            let path = format!("/proc/irq/{irq}/smp_affinity_list");
            assert!(device.0.contains(&(path, core.into())), "{}", ACTIONS[irq]);
        }
    }
}
