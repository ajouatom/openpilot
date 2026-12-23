//! Device and rehearsal use the same boot protocol. Only the rehearsal can
//! resolve paths relative to a private simulation directory.
use super::{isolated, state::Store};
use std::{env, io, net::Ipv4Addr, path::Path, process::Command};

#[derive(Clone, Copy, Debug)]
pub(super) enum Entry {
    Trial,
    Rehearsal(Ipv4Addr),
    Device(Ipv4Addr),
}

impl Entry {
    pub fn open(kind: &str, args: &mut impl Iterator<Item = String>) -> io::Result<Store> {
        if kind == "trial" {
            let root = isolated()?;
            return Store::open(Self::Trial, root.clone(), root.join("watch"));
        }
        // The address belongs to the current launch. Never persist a DHCP
        // lease in a candidate, rollback record or the offline recovery copy.
        let ip: Ipv4Addr = args
            .next()
            .and_then(|s| s.parse().ok())
            .ok_or_else(|| io::Error::other("missing device IPv4 address"))?;
        match kind {
            "device-trial" if ip.is_documentation() => {
                let root = isolated()?;
                Store::open(
                    Self::Rehearsal(ip),
                    root.join("data/carrot"),
                    root.join("watch"),
                )
            }
            "device"
                if ip.is_private()
                    && cfg!(target_arch = "aarch64")
                    && Path::new("/AGNOS").is_file()
                    && Path::new("/TICI").is_file()
                    && env::var_os("SIMULATION").is_none()
                    && env::var_os("OPENPILOT_PREFIX").is_none_or(|p| p == "d")
                    && env::var_os("PARAMS_ROOT").is_none_or(|p| p == "/data/params") =>
            {
                Store::open(
                    Self::Device(ip),
                    "/data/carrot".into(),
                    "/tmp/carrot_web_watchdog".into(),
                )
            }
            _ => Err(io::Error::other("invalid device environment or address")),
        }
    }

    pub fn address(self, saved: Option<Ipv4Addr>) -> io::Result<Ipv4Addr> {
        match (self, saved) {
            (Self::Trial, Some(ip)) if ip.octets()[..3] == [192, 0, 2] => Ok(ip),
            (Self::Device(ip) | Self::Rehearsal(ip), None) => Ok(ip),
            _ => Err(io::Error::other("invalid release address")),
        }
    }

    pub fn command(self, exe: &Path) -> Command {
        let mut command = Command::new(exe);
        match self {
            Self::Trial => command.arg("trial"),
            Self::Rehearsal(ip) => command.arg("device-trial").arg(ip.to_string()),
            Self::Device(ip) => command.arg("device").arg(ip.to_string()),
        };
        command
    }
}
