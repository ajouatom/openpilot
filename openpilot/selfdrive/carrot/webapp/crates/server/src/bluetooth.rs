//! The host opts into BlueZ; the existing HID daemon remains the only input reader.
mod bluez;
#[cfg(test)]
mod http_tests;
mod radio;
mod storage;
#[cfg(test)]
mod tests;

use bluez::Bluez;
use carrot_protocol::bluetooth::{BluetoothChange, BluetoothStatus, PairPrompt, RemoteDevice};
use radio::Radio;
use std::sync::Arc;
use storage::Storage;
use tokio::sync::Mutex;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Failure {
    Invalid,
    Missing,
    Conflict,
    Unavailable,
}

#[derive(Debug, Default)]
struct RadioState {
    powered: bool,
    discovering: bool,
    devices: Vec<RemoteDevice>,
    pairing: Option<String>,
    prompt: Option<PairPrompt>,
    failed: Option<String>,
}

fn valid_address(address: &str) -> bool {
    address.len() == 17
        && address.bytes().enumerate().all(|(index, b)| {
            if index % 3 == 2 {
                b == b':'
            } else {
                b.is_ascii_digit() || (b'A'..=b'F').contains(&b)
            }
        })
}

fn address(value: &str) -> Result<String, Failure> {
    let mac = value.to_ascii_uppercase();
    valid_address(&mac).then_some(mac).ok_or(Failure::Invalid)
}

#[derive(Clone)]
pub struct Bluetooth(Arc<Host>);

struct Host {
    bluez: Bluez,
    radio: Radio,
    storage: Arc<Storage>,
    writable: bool,
    changes: Mutex<()>,
}

impl Bluetooth {
    /// Construction is inert. Only a request to the attached host may open the system bus.
    pub fn system(writable: bool) -> Self {
        Self(Arc::new(Host {
            bluez: Bluez::new(),
            radio: Radio::default(),
            storage: Arc::new(Storage::new(
                "/data/carrot/bluetooth.json".into(),
                "/dev/shm/carrot-bluetooth".into(),
            )),
            writable,
            changes: Mutex::new(()),
        }))
    }

    pub(crate) fn writable(&self) -> bool {
        self.0.writable
    }

    pub(crate) async fn status(&self) -> Result<BluetoothStatus, Failure> {
        self.0.status().await
    }

    pub(crate) async fn change(&self, change: BluetoothChange) -> Result<BluetoothStatus, Failure> {
        if !self.writable() {
            return Err(Failure::Unavailable);
        }
        let host = self.0.clone();
        // Keep both halves of disconnect/forget together if the browser leaves mid-request.
        tokio::spawn(async move {
            let _guard = host.changes.try_lock().map_err(|_| Failure::Conflict)?;
            host.apply(change).await?;
            host.status().await
        })
        .await
        .map_err(|_| Failure::Unavailable)?
    }
}

impl Host {
    async fn files<T: Send + 'static>(
        &self,
        op: impl FnOnce(&Storage) -> Result<T, Failure> + Send + 'static,
    ) -> Result<T, Failure> {
        let files = self.storage.clone();
        tokio::task::spawn_blocking(move || op(&files))
            .await
            .map_err(|_| Failure::Unavailable)?
    }

    async fn status(&self) -> Result<BluetoothStatus, Failure> {
        let enabled = self.radio.enabled().await?;
        if !enabled {
            return Ok(BluetoothStatus::default());
        }
        // A missing or restarting adapter is different from a disabled radio.
        let mut state = self.bluez.snapshot().await.unwrap_or_default();
        let (mut configs, (learning, button)) = self
            .files(|files| Ok((files.configs()?, files.runtime())))
            .await?;
        for device in &mut state.devices {
            if device.paired {
                device.config = configs.remove(&device.address);
            }
        }
        Ok(BluetoothStatus {
            enabled,
            available: state.powered,
            discovering: state.discovering,
            devices: state.devices,
            pairing: state.pairing,
            prompt: state.prompt,
            failed: state.failed,
            learning,
            button,
        })
    }

    async fn require_paired(&self, mac: &str, connected: bool) -> Result<(), Failure> {
        let snapshot = self.bluez.snapshot().await?;
        let device = snapshot
            .devices
            .iter()
            .find(|device| device.address == mac)
            .ok_or(Failure::Missing)?;
        if !device.paired || (connected && !device.connected) {
            return Err(Failure::Conflict);
        }
        Ok(())
    }

    async fn apply(&self, change: BluetoothChange) -> Result<(), Failure> {
        use BluetoothChange::*;
        match change {
            Radio { enabled } => {
                self.bluez.close().await;
                if !enabled {
                    self.files(Storage::stop_learning).await?;
                }
                self.radio.set(enabled).await
            }
            Scan {} => self.bluez.scan().await,
            Pair { address: raw } => self.bluez.action(&address(&raw)?, "pair").await,
            Cancel { address: raw } => self.bluez.action(&address(&raw)?, "cancel").await,
            Answer { id, value } => self.bluez.answer(&id, &value).await,
            Connect { address: raw } => self.bluez.action(&address(&raw)?, "connect").await,
            Disconnect { address: raw } => {
                let mac = address(&raw)?;
                self.bluez.action(&mac, "disconnect").await?;
                self.files(move |files| files.cancel(&mac)).await
            }
            Forget { address: raw } => {
                let mac = address(&raw)?;
                self.bluez.action(&mac, "forget").await?;
                self.files(move |files| files.forget(&mac)).await
            }
            Save {
                address: raw,
                config,
            } => {
                let mac = address(&raw)?;
                self.require_paired(&mac, false).await?;
                self.files(move |files| files.save(&mac, config)).await
            }
            Learn {
                address: raw,
                enabled,
            } => {
                let mac = address(&raw)?;
                if enabled {
                    self.require_paired(&mac, true).await?;
                }
                self.files(move |files| files.learn(&mac, enabled)).await
            }
        }
    }
}
