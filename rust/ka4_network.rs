// Shared by the offroad home screen and the Carrot Web network worker.
// Only choose a display address. Never change routes, APs or NetworkAddress.
use std::net::Ipv4Addr;
use std::process::{Command, Stdio};
use std::time::Duration;

pub fn display() -> String {
    let output = Command::new("ip")
        .args(["-o", "-4", "addr", "show", "scope", "global"])
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .ok()
        .and_then(|mut child| {
            openpilot_process_supervision::capture_output(&mut child, Duration::from_millis(800)).ok()
        });
    output.filter(|out| out.status.success())
        .and_then(|out| select(&String::from_utf8_lossy(&out.stdout)))
        .unwrap_or_else(|| "Offline".to_owned())
}

fn select(rows: &str) -> Option<String> {
    rows.lines().filter_map(|line| {
        let mut fields = line.split_whitespace();
        let dev = fields.nth(1)?.split('@').next()?;
        if fields.next()? != "inet" {
            return None;
        }
        let ip: Ipv4Addr = fields.next()?.split('/').next()?.parse().ok()?;
        if ip.is_loopback() || ip.is_unspecified() || ip.is_link_local() || ip.is_multicast()
            || matches!(ip.octets(), [192, 168, 60, _] | [172, 29, 77, _])
        {
            return None;
        }
        let class = match dev {
            "wlan0" | "wlan1" if ip.octets() == [192, 168, 43, 1] => (1, "HOTSPOT"),
            "wlan0" | "wlan1" => (0, "Wi-Fi"),
            "ppp0" | "wwan0" => (2, "LTE"),
            _ => return None,
        };
        Some((class.0, format!("{} {ip}", class.1)))
    }).min_by_key(|entry| entry.0).map(|entry| entry.1)
}

#[cfg(test)]
mod tests {
    use super::select;
    #[test]
    fn onepack_display_priority() {
        let base = "1: tailscale0 inet 100.64.0.2/32\n2: wljetson0 inet 172.29.77.1/24\n3: wlan0 inet 192.168.60.2/24";
        assert_eq!(select(base), None);
        let lte = format!("{base}\n4: wwan0 inet 10.1.2.3/32");
        assert_eq!(select(&lte).as_deref(), Some("LTE 10.1.2.3"));
        let ap = format!("{lte}\n5: wlan1 inet 192.168.43.1/24");
        assert_eq!(select(&ap).as_deref(), Some("HOTSPOT 192.168.43.1"));
        let wifi = format!("{ap}\n6: wlan0 inet 192.168.1.20/24");
        assert_eq!(select(&wifi).as_deref(), Some("Wi-Fi 192.168.1.20"));
    }
}
