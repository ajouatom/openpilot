//! The host opts into station queries separately from Params access.
use carrot_protocol::stock::{StockNetwork, WifiNetwork};
use rustix::fs::{OFlags, fcntl_setfl};
use std::{
    cmp::Reverse,
    collections::BTreeMap,
    io::{ErrorKind, Read},
    net::Ipv4Addr,
    process::{Command, Stdio},
    sync::{Arc, Mutex},
    thread,
    time::{Duration, Instant},
};

const REFRESH: Duration = Duration::from_secs(15);
const WIFI: &[&str] = &[
    "-f",
    "ACTIVE,SSID,SECURITY,SIGNAL",
    "dev",
    "wifi",
    "list",
    "ifname",
    "wlan0",
    "--rescan",
    "no",
];
const ADDRESS: &[&str] = &["-f", "IP4.ADDRESS", "dev", "show", "wlan0"];

type Cached<T> = Arc<dyn Fn() -> Option<T> + Send + Sync>;

#[derive(Clone)]
pub struct NetworkSource {
    station: Cached<StockNetwork>,
    address: Cached<Option<String>>,
}

impl NetworkSource {
    /// The system overview only needs the address. Do not list nearby networks there.
    pub fn wlan0() -> Self {
        let address = Self::cached(|| nmcli(ADDRESS, 4096).map(|s| ipv4(&s)));
        let station_ip = address.clone();
        let station = Self::cached(move || {
            let wifi = nmcli(WIFI, 64 * 1024)?;
            Some(StockNetwork {
                networks: networks(&wifi),
                ipv4: station_ip().flatten(),
            })
        });
        Self { station, address }
    }

    fn cached<T: Clone + Send + 'static>(
        query: impl Fn() -> Option<T> + Send + Sync + 'static,
    ) -> Cached<T> {
        let cache = Mutex::new(None::<(Instant, Option<T>)>);
        Arc::new(move || {
            // Don't queue blocking workers behind a slow NetworkManager. Back off on errors too.
            let mut guard = cache.try_lock().ok()?;
            if let Some((checked, data)) = &*guard
                && checked.elapsed() < REFRESH
            {
                return data.clone();
            }
            let data = query();
            *guard = Some((Instant::now(), data.clone()));
            data
        })
    }

    #[cfg(test)]
    pub(crate) fn fixture(data: StockNetwork) -> Self {
        let ip = data.ipv4.clone();
        Self {
            address: Self::cached(move || Some(ip.clone())),
            station: Self::cached(move || Some(data.clone())),
        }
    }

    /// Call on a blocking worker. Failure and a successful empty list are distinct.
    pub(crate) fn read(&self) -> Option<StockNetwork> {
        (self.station)()
    }

    pub(crate) fn address(&self) -> Result<Option<String>, carrot_platform::ReadError> {
        (self.address)().ok_or(carrot_platform::ReadError::Io)
    }
}

fn nmcli(args: &[&str], limit: usize) -> Option<String> {
    read_cli(
        Command::new("/usr/bin/nmcli")
            .args(["-t", "--colors", "no", "--escape", "yes", "--wait", "1"])
            .args(args),
        limit,
    )
}

/// Bounded stdout for fixed, read-only NetworkManager and ModemManager commands.
pub(crate) fn read_cli(command: &mut Command, limit: usize) -> Option<String> {
    let deadline = Instant::now() + Duration::from_secs(2);
    let mut child = command
        .env_clear()
        .env("LC_ALL", "C.UTF-8")
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::null())
        .spawn()
        .ok()?;
    // The CLI's own timeout is not a wall-clock deadline. Drain the pipe while polling so
    // even a full pipe or stalled D-Bus request cannot block a worker forever.
    let output = (|| {
        let stdout = child.stdout.take()?;
        fcntl_setfl(&stdout, OFlags::NONBLOCK).ok()?;
        let mut reader = stdout.take(limit as u64 + 1);
        let mut bytes = Vec::new();
        while Instant::now() < deadline {
            match reader.read_to_end(&mut bytes) {
                Ok(_) if bytes.len() > limit => return None,
                Ok(_) => {
                    if let Some(status) = child.try_wait().ok()? {
                        return status.success().then_some(bytes);
                    }
                }
                Err(e) if e.kind() == ErrorKind::WouldBlock => {}
                Err(_) => return None,
            }
            thread::sleep(Duration::from_millis(10));
        }
        None
    })();
    if output.is_none() {
        let _ = child.kill();
    }
    let _ = child.wait();
    String::from_utf8(output?).ok()
}

fn ipv4(output: &str) -> Option<String> {
    output.lines().find_map(|line| {
        let (key, value) = line.split_once(':')?;
        key.strip_prefix("IP4.ADDRESS[")?
            .strip_suffix(']')?
            .parse::<u32>()
            .ok()?;
        let (ip, prefix) = value.trim().split_once('/')?;
        let ip = ip.parse::<Ipv4Addr>().ok()?;
        (prefix.parse::<u8>().ok()? <= 32).then(|| ip.to_string())
    })
}

fn network(line: &str) -> Option<WifiNetwork> {
    let mut fields = [String::new(), String::new(), String::new(), String::new()];
    let mut index = 0;
    let mut chars = line.chars();
    while let Some(ch) = chars.next() {
        match ch {
            ':' if index < 3 => index += 1,
            '\\' => match chars.next()? {
                escaped @ (':' | '\\') => fields[index].push(escaped),
                _ => return None,
            },
            ':' => return None,
            c if c.is_control() => return None,
            c => fields[index].push(c),
        }
    }
    let [active, ssid, security, signal] = fields;
    if index != 3 || ssid.trim().is_empty() || ssid.len() > 32 || security.len() > 128 {
        return None;
    }
    Some(WifiNetwork {
        connected: match active.as_str() {
            "yes" => true,
            "no" => false,
            _ => return None,
        },
        ssid,
        security,
        signal: signal.parse().ok().filter(|&n| n <= 100),
    })
}

fn networks(output: &str) -> Vec<WifiNetwork> {
    let mut seen = BTreeMap::<String, WifiNetwork>::new();
    let rank = |ap: &WifiNetwork| (ap.connected, ap.signal);
    for ap in output.lines().filter_map(network) {
        if seen.get(&ap.ssid).is_none_or(|old| rank(&ap) > rank(old)) {
            seen.insert(ap.ssid.clone(), ap);
        }
    }
    // Stable sort keeps equal signals in SSID order. Never lose a weak active AP.
    let mut list: Vec<_> = seen.into_values().collect();
    list.sort_by_key(|ap| Reverse(rank(ap)));
    list.truncate(128);
    list
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::{AtomicUsize, Ordering};

    #[test]
    fn reads_are_lazy_shared_and_back_off_even_on_failure() {
        let count = Arc::new(AtomicUsize::new(0));
        let calls = count.clone();
        let source = NetworkSource::cached(move || {
            calls.fetch_add(1, Ordering::Relaxed);
            None::<StockNetwork>
        });
        assert_eq!(count.load(Ordering::Relaxed), 0);
        assert!(source().is_none());
        assert!(source.clone()().is_none());
        assert_eq!(count.load(Ordering::Relaxed), 1);
        let empty = NetworkSource::fixture(StockNetwork {
            ipv4: None,
            networks: vec![],
        });
        assert!(empty.read().unwrap().networks.is_empty());
    }

    #[test]
    fn connected_beats_stronger_duplicates_and_escaped_names_round_trip() {
        let list = networks(
            "no:Z:--:60\nno:A:WPA2:20\nno:A:WPA3:60\nyes:집\\:a\\\\b:WPA2:2\nno:집\\:a\\\\b:--:99\n\
             no::WPA2:50\nno:bad:WPA2:120\nno:extra:field:--:2\nno:bad\\x:--:10\n",
        );
        assert_eq!(list.len(), 4);
        assert_eq!(list[0].ssid, "집:a\\b");
        assert!(list[0].connected);
        assert_eq!(list[0].signal, Some(2));
        assert_eq!(list[1].ssid, "A");
        assert_eq!(list[1].security, "WPA3");
        assert_eq!(list[2].ssid, "Z");
        assert_eq!(list[3].signal, None);
    }

    #[test]
    fn limit_is_applied_after_ranking() {
        let mut rows = String::new();
        for i in 0..140 {
            rows.push_str(&format!("no:nearby{i}:--:80\n"));
        }
        rows.push_str("yes:home:WPA2:1\n");
        let result = networks(&rows);
        assert_eq!(result.len(), 128);
        assert_eq!(result[0].ssid, "home");
    }

    #[test]
    fn only_valid_station_addresses_are_returned() {
        let raw = "OTHER:192.0.2.1/24\nIP4.ADDRESS[1]:192.0.2.3/33\nIP4.ADDRESS[2]:192.0.2.4/24\n";
        assert_eq!(ipv4(raw).as_deref(), Some("192.0.2.4"));
        assert_eq!(ipv4("IP4.ADDRESS[1]:internal error"), None);
    }
}
