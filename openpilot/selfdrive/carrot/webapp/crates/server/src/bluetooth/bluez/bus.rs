use super::{Failure, RadioState, RemoteDevice};
use serde::Serialize;
use std::collections::HashMap;
use std::time::Duration;
use tokio::time::timeout;
use zbus::zvariant::{DynamicType, ObjectPath, OwnedValue, Value};
use zbus::{Connection, Message, fdo::ManagedObjects, names::OwnedUniqueName};

const ADAPTER: &str = "org.bluez.Adapter1";
const DEVICE: &str = "org.bluez.Device1";
const B1_SERVICE: &str = "db340a90-804c-4ead-af37-8a0e6af754a1";
const MANAGER: &str = "org.bluez.AgentManager1";
pub(super) const AGENT: &str = "/org/carrot/BluetoothAgent";

type Props = HashMap<String, OwnedValue>;

fn text<'a>(props: &'a Props, key: &str) -> Option<&'a str> {
    props
        .get(key)
        .and_then(|value| <&str>::try_from(value).ok())
}

fn flag(props: &Props, key: &str) -> bool {
    props
        .get(key)
        .and_then(|value| bool::try_from(value).ok())
        .unwrap_or(false)
}

fn map_error(error: zbus::Error) -> Failure {
    if let zbus::Error::MethodError(name, _, _) = error {
        match name.as_str() {
            "org.freedesktop.DBus.Error.UnknownObject" | "org.bluez.Error.DoesNotExist" => {
                return Failure::Missing;
            }
            "org.bluez.Error.InProgress"
            | "org.bluez.Error.AlreadyExists"
            | "org.bluez.Error.NotReady" => return Failure::Conflict,
            "org.bluez.Error.InvalidArguments" => return Failure::Invalid,
            _ => {}
        }
    }
    Failure::Unavailable
}

pub(super) struct Bus {
    pub connection: Connection,
    pub owner: OwnedUniqueName,
}

impl Bus {
    // Resolve the owner anew for each operation. A restarted daemon cannot
    // receive follow-up commands for an old daemon's device or agent.
    pub async fn open(connection: Connection) -> Result<Self, Failure> {
        let dbus = "org.freedesktop.DBus";
        let reply = connection
            .call_method(
                Some(dbus),
                "/org/freedesktop/DBus",
                Some(dbus),
                "GetNameOwner",
                &"org.bluez",
            )
            .await
            .map_err(map_error)?;
        if reply.header().sender().map(|sender| sender.as_str()) != Some(dbus) {
            return Err(Failure::Unavailable);
        }
        let owner = reply.body().deserialize().map_err(map_error)?;
        Ok(Self { connection, owner })
    }

    async fn call(
        &self,
        path: &str,
        interface: &str,
        method: &str,
        body: &(impl Serialize + DynamicType + Sync),
        seconds: u64,
    ) -> Result<Message, Failure> {
        let Ok(result) = timeout(
            Duration::from_secs(seconds),
            self.connection.call_method(
                Some(self.owner.as_str()),
                path,
                Some(interface),
                method,
                body,
            ),
        )
        .await
        else {
            if method == "Pair" {
                self.cancel(path).await;
            }
            return Err(Failure::Unavailable);
        };
        let reply = match result {
            // Pair can establish the connection before our explicit Connect.
            Err(zbus::Error::MethodError(name, _, reply))
                if method == "Connect" && name.as_str() == "org.bluez.Error.AlreadyConnected" =>
            {
                reply
            }
            result => result.map_err(map_error)?,
        };
        if reply.header().sender().map(|sender| sender.as_str()) != Some(self.owner.as_str()) {
            return Err(Failure::Unavailable);
        }
        Ok(reply)
    }

    pub async fn objects(&self) -> Result<ManagedObjects, Failure> {
        self.call(
            "/",
            "org.freedesktop.DBus.ObjectManager",
            "GetManagedObjects",
            &(),
            10,
        )
        .await?
        .body()
        .deserialize()
        .map_err(map_error)
    }

    pub async fn discovery(&self, path: &str, start: bool) -> Result<(), Failure> {
        let method = if start {
            "StartDiscovery"
        } else {
            "StopDiscovery"
        };
        self.call(path, ADAPTER, method, &(), 10).await?;
        Ok(())
    }

    pub async fn register(&self) -> Result<(), Failure> {
        let agent = ObjectPath::try_from(AGENT).map_err(|_| Failure::Unavailable)?;
        self.call(
            "/org/bluez",
            MANAGER,
            "RegisterAgent",
            &(agent, "KeyboardDisplay"),
            10,
        )
        .await?;
        Ok(())
    }

    pub async fn unregister(&self) {
        if let Ok(agent) = ObjectPath::try_from(AGENT) {
            let _ = self
                .call("/org/bluez", MANAGER, "UnregisterAgent", &agent, 5)
                .await;
        }
    }

    pub async fn pair(&self, path: &str) -> Result<(), Failure> {
        self.call(path, DEVICE, "Pair", &(), 90).await?;
        Ok(())
    }

    pub async fn trust_and_connect(&self, path: &str) -> Result<(), Failure> {
        self.call(
            path,
            "org.freedesktop.DBus.Properties",
            "Set",
            &(DEVICE, "Trusted", Value::Bool(true)),
            10,
        )
        .await?;
        self.action(path, "connect").await
    }

    pub async fn cancel(&self, path: &str) {
        let _ = timeout(
            Duration::from_secs(5),
            self.connection.call_method(
                Some(self.owner.as_str()),
                path,
                Some(DEVICE),
                "CancelPairing",
                &(),
            ),
        )
        .await;
    }

    pub async fn action(&self, path: &str, action: &str) -> Result<(), Failure> {
        match action {
            "forget" => {
                let (adapter, _) = path.rsplit_once('/').ok_or(Failure::Missing)?;
                let target = ObjectPath::try_from(path).map_err(|_| Failure::Missing)?;
                self.call(adapter, ADAPTER, "RemoveDevice", &target, 10)
                    .await?;
            }
            "connect" | "disconnect" => {
                let method = if action == "connect" {
                    "Connect"
                } else {
                    "Disconnect"
                };
                self.call(path, DEVICE, method, &(), 30).await?;
            }
            _ => return Err(Failure::Invalid),
        }
        Ok(())
    }
}

pub(super) fn adapter(objects: &ManagedObjects) -> Result<String, Failure> {
    objects
        .iter()
        .filter(|(_, ifaces)| {
            ifaces
                .get(ADAPTER)
                .is_some_and(|props| flag(props, "Powered"))
        })
        .map(|(path, _)| path.as_str())
        .min()
        .map(str::to_owned)
        .ok_or(Failure::Unavailable)
}

pub(super) fn locate(objects: &ManagedObjects, address: &str) -> Result<String, Failure> {
    let mut matches = objects.iter().filter(|(_, ifaces)| {
        ifaces
            .get(DEVICE)
            .and_then(|props| text(props, "Address"))
            .is_some_and(|mac| mac.eq_ignore_ascii_case(address))
    });
    let (path, _) = matches.next().ok_or(Failure::Missing)?;
    if matches.next().is_some() {
        return Err(Failure::Conflict);
    }
    Ok(path.as_str().to_owned())
}

pub(super) fn radio(objects: &ManagedObjects) -> RadioState {
    let mut state = RadioState::default();
    for ifaces in objects.values() {
        if let Some(props) = ifaces.get(ADAPTER) {
            state.powered |= flag(props, "Powered");
            state.discovering |= flag(props, "Discovering");
        }
        let Some(props) = ifaces.get(DEVICE) else {
            continue;
        };
        let Some(address) = text(props, "Address") else {
            continue;
        };
        let address = address.to_ascii_uppercase();
        if !super::super::valid_address(&address) {
            continue;
        }
        // User-provided aliases are fine for display, never for registration.
        let b1 = text(props, "Name") == Some("Carrot-B1")
            && props
                .get("UUIDs")
                .and_then(|values| values.try_clone().ok())
                .and_then(|values| Vec::<String>::try_from(values).ok())
                .is_some_and(|ids| ids.iter().any(|id| id.eq_ignore_ascii_case(B1_SERVICE)));
        let name = text(props, "Name")
            .filter(|s| !s.is_empty())
            .or_else(|| text(props, "Alias"));
        let battery = ifaces
            .get("org.bluez.Battery1")
            .and_then(|props| props.get("Percentage"))
            .and_then(|n| u8::try_from(n).ok())
            .filter(|n| *n <= 100);
        state.devices.push(RemoteDevice {
            address,
            name: name.unwrap_or_default().chars().take(248).collect(),
            b1: b1.then_some(true),
            paired: flag(props, "Paired"),
            connected: flag(props, "Connected"),
            battery,
            config: None,
        });
    }
    state.devices.sort_by(|a, b| a.address.cmp(&b.address));
    state
}
