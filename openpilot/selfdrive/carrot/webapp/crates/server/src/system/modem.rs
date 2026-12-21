//! Only Tici uses ModemManager. Other devices publish a local PPP snapshot.
use crate::settings::network::read_cli;
use carrot_platform::{ReadError, SystemFiles};
use carrot_protocol::system::SystemSnapshot;
use serde_json::Value;
use std::{
    path::{Path, PathBuf},
    process::Command,
    sync::Mutex,
    time::{Duration, Instant},
};

pub(super) struct ModemSource {
    root: PathBuf,
    cache: Mutex<Option<(Instant, Modem)>>,
}

impl ModemSource {
    pub(super) fn new(root: &Path) -> Self {
        Self {
            root: root.to_owned(),
            cache: Mutex::new(None),
        }
    }

    pub(super) fn populate(&self, snapshot: &mut SystemSnapshot) {
        let modem = match snapshot.identity.device_type.as_deref() {
            Some("tici") if self.root == Path::new("/") => self.query(),
            Some("tici") | None => return,
            Some(_) => match SystemFiles::modem(&self.root) {
                Ok(bytes) => Modem::ppp(&bytes),
                Err(ReadError::MissingFile) => return,
                Err(_) => Modem::FAILED,
            },
        };
        modem.apply(snapshot);
    }

    fn query(&self) -> Modem {
        // Never queue blocking workers on D-Bus. Cache only selected fields, including errors.
        let Ok(mut cache) = self.cache.try_lock() else {
            return Modem::FAILED;
        };
        if let Some((checked, modem)) = &*cache
            && checked.elapsed() < Duration::from_secs(15)
        {
            return modem.clone();
        }
        let modem = read_cli(
            Command::new("/usr/bin/mmcli").args(["-m", "any", "--output-json"]),
            64 * 1024,
        )
        .map_or(Modem::FAILED, |output| Modem::qmi(output.as_bytes()));
        *cache = Some((Instant::now(), modem.clone()));
        modem
    }
}

type Field = Result<Option<String>, ()>;

#[derive(Clone)]
struct Modem {
    imei: Field,
    modem_version: Field,
    sim_state: Field,
    carrier: Field,
    technology: Field,
    state: Field,
}

impl Modem {
    const FAILED: Self = Self {
        imei: Err(()),
        modem_version: Err(()),
        sim_state: Err(()),
        carrier: Err(()),
        technology: Err(()),
        state: Err(()),
    };

    fn ppp(bytes: &[u8]) -> Self {
        let Ok(data @ Value::Object(_)) = serde_json::from_slice(bytes) else {
            return Self::FAILED;
        };
        Self {
            imei: imei(&data["imei"]),
            modem_version: text(&data["modem_version"]),
            sim_state: text(&data["sim_state"]),
            carrier: text(&data["operator"]),
            technology: text(&data["network_type"]),
            state: text(&data["state"]),
        }
    }

    fn qmi(bytes: &[u8]) -> Self {
        let Ok(data) = serde_json::from_slice::<Value>(bytes) else {
            return Self::FAILED;
        };
        let modem = &data["modem"];
        let generic = &modem["generic"];
        let mut result = Self::FAILED;
        if generic.is_object() {
            result.imei = imei(&generic["equipment-identifier"]);
            result.modem_version = text(&generic["revision"]);
            result.sim_state = sim_state(generic);
            result.technology = technology(&generic["access-technologies"]);
            result.state = text(&generic["state"]);
        }
        if modem.is_object() {
            result.carrier = match &modem["3gpp"] {
                Value::Null => Ok(None),
                cellular if cellular.is_object() => text(&cellular["operator-name"]),
                _ => Err(()),
            };
        }
        result
    }

    fn apply(self, snapshot: &mut SystemSnapshot) {
        let mut read = |name: &str, field: Field| {
            field.unwrap_or_else(|()| {
                snapshot.failed_fields.push(name.into());
                None
            })
        };
        snapshot.identity.imei = read("imei", self.imei);
        let net = &mut snapshot.connectivity;
        net.modem_version = read("modem_version", self.modem_version);
        net.sim_state = read("sim_state", self.sim_state);
        net.carrier = read("carrier", self.carrier);
        net.technology = read("technology", self.technology).map(|s| s.to_ascii_uppercase());
        net.state = read("state", self.state).map(|s| s.to_ascii_uppercase());
    }
}

fn imei(value: &Value) -> Field {
    // Same AT+CGSN validation as system/hardware/tici/modem.py.
    let id = text(value)?;
    if let Some(id) = &id
        && (!(14..=17).contains(&id.len()) || !id.bytes().all(|c| c.is_ascii_digit()))
    {
        return Err(());
    }
    Ok(id)
}

fn text(value: &Value) -> Field {
    match value {
        Value::Null => Ok(None),
        Value::String(s) => match s.trim() {
            "" | "--" => Ok(None),
            s if s.len() <= 256 && !s.chars().any(char::is_control) => Ok(Some(s.into())),
            _ => Err(()),
        },
        _ => Err(()),
    }
}

fn sim_state(generic: &Value) -> Field {
    match &generic["sim"] {
        Value::Null => return Ok(None),
        Value::String(s) if matches!(s.as_str(), "--" | "/") => return Ok(Some("ABSENT".into())),
        Value::String(s) if s.starts_with('/') => (),
        _ => return Err(()),
    }
    Ok(
        text(&generic["unlock-required"])?.map(|lock| match lock.as_str() {
            "none" => "READY".into(),
            "unknown" => "UNKNOWN".into(),
            "sim-pin" | "sim-pin2" | "sim-puk" | "sim-puk2" => {
                lock.replace('-', " ").to_ascii_uppercase()
            }
            _ => "LOCKED".into(),
        }),
    )
}

fn technology(access: &Value) -> Field {
    let Value::Array(names) = access else {
        return if text(access)?.is_none() {
            Ok(None)
        } else {
            Err(())
        };
    };
    let mut best = None;
    for name in names {
        let candidate = match name.as_str().ok_or(())? {
            "lte" => (3, "LTE"),
            "umts" | "hsdpa" | "hsupa" | "hspa" | "hspa-plus" => (2, "UTRAN"),
            "gsm" | "gsm-compact" | "gprs" | "edge" => (1, "GSM"),
            _ => continue,
        };
        best = best.max(Some(candidate));
    }
    Ok(best.map(|(_, name)| name.into()))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ppp_keeps_valid_fields_and_ignores_private_data() {
        let mut snapshot = SystemSnapshot::default();
        Modem::ppp(
            br#"{"imei":"351234567890123","iccid":"private","network_type":"nr",
            "operator":false,"sim_state":"READY","state":"CONNECTED"}"#,
        )
        .apply(&mut snapshot);
        assert_eq!(snapshot.identity.imei.as_deref(), Some("351234567890123"));
        assert_eq!(snapshot.connectivity.technology.as_deref(), Some("NR"));
        assert_eq!(snapshot.failed_fields, ["carrier"]);
        assert!(
            !serde_json::to_string(&snapshot)
                .unwrap()
                .contains("private")
        );
    }

    #[test]
    fn qmi_maps_locks_and_prioritizes_lte() {
        let mut snapshot = SystemSnapshot::default();
        Modem::qmi(br#"{"modem":{"generic":{"equipment-identifier":"bad","revision":"EG25",
          "sim":"/org/freedesktop/ModemManager1/SIM/0","unlock-required":"sim-pin",
          "state":"locked","access-technologies":["lte","hspa"]},"3gpp":{"operator-name":"Carrier"}}}"#)
            .apply(&mut snapshot);
        let net = snapshot.connectivity;
        assert_eq!(net.technology.as_deref(), Some("LTE"));
        assert_eq!(net.carrier.as_deref(), Some("Carrier"));
        assert_eq!(net.sim_state.as_deref(), Some("SIM PIN"));
        assert_eq!(net.modem_version.as_deref(), Some("EG25"));
        assert_eq!(net.state.as_deref(), Some("LOCKED"));
        assert_eq!(snapshot.failed_fields, ["imei"]);
    }

    #[test]
    fn missing_readings_are_distinct_from_invalid_data() {
        let mut snapshot = SystemSnapshot::default();
        Modem::qmi(br#"{"modem":{"generic":{"sim":"--","state":"--"}}}"#).apply(&mut snapshot);
        assert!(snapshot.failed_fields.is_empty());
        assert_eq!(snapshot.connectivity.sim_state.as_deref(), Some("ABSENT"));
        assert_eq!(snapshot.connectivity.state, None);
        Modem::ppp(b"invalid").apply(&mut snapshot);
        assert_eq!(snapshot.failed_fields.len(), 6);
    }
}
