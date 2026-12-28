//! The host opts into BlueZ; the existing HID daemon remains the only input reader.
mod bluez;
mod board;
#[cfg(test)]
mod board_tests;
#[cfg(test)]
mod http_tests;
mod radio;
mod storage;
#[cfg(test)]
mod tests;

use bluez::Bluez;
use board::Board;
use carrot_platform::{Params, WriteError};
use carrot_protocol::bluetooth::{
    B1Status, BluetoothChange, BluetoothStatus, PairPrompt, RemoteDevice,
};
use radio::Radio;
use std::{
    path::{Path, PathBuf},
    sync::Arc,
};
use storage::Storage;
pub(crate) use storage::require_stationary;
use tokio::sync::{Mutex, watch};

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
    Params::valid_bluetooth_address(address)
}

impl From<WriteError> for Failure {
    fn from(value: WriteError) -> Self {
        match value {
            WriteError::Forbidden => Self::Invalid,
            WriteError::Conflict => Self::Conflict,
            WriteError::Unavailable => Self::Unavailable,
        }
    }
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
    monitor: Mutex<()>,
    b1: Mutex<Option<B1Status>>,
    board: Option<Board>,
}

const RUNTIME: &str = "/dev/shm/carrot-bluetooth";

impl Bluetooth {
    /// Construction is inert. Only a request to the attached host may open the system bus.
    pub fn system(writable: bool) -> Self {
        Self::attach(writable, None)
    }

    /// The device host also runs the Carrot-B1 controller of this checkout. Maintenance starts
    /// it, and a lock keeps a second host from running another one.
    pub fn device(python: PathBuf, checkout: PathBuf) -> Self {
        let board = Board::new(python, checkout, Path::new(RUNTIME));
        Self::attach(true, Some(board))
    }

    fn attach(writable: bool, board: Option<Board>) -> Self {
        Self(Arc::new(Host {
            bluez: Bluez::new(),
            radio: Radio::default(),
            storage: Arc::new(Storage::new(
                "/data/carrot/bluetooth.json".into(),
                RUNTIME.into(),
            )),
            writable,
            changes: Mutex::new(()),
            monitor: Mutex::new(()),
            b1: Mutex::default(),
            board,
        }))
    }

    pub(crate) fn writable(&self) -> bool {
        self.0.writable
    }

    /// Run the attached board controller and observe its files. The host itself never issues
    /// GATT commands.
    pub(crate) async fn monitor(&self, shutdown: watch::Receiver<bool>) {
        let Ok(_owner) = self.0.monitor.try_lock() else {
            return;
        };
        tokio::join!(self.observe(shutdown.clone()), async {
            if let Some(board) = &self.0.board {
                board.run(shutdown).await;
            }
        });
    }

    async fn observe(&self, mut shutdown: watch::Receiver<bool>) {
        let host = &self.0;
        while !*shutdown.borrow() {
            {
                let mut snapshot = host.b1.lock().await;
                *snapshot = host.files(Storage::b1_status).await.ok();
                host.describe(snapshot.as_mut());
            }
            tokio::select! {
                _ = tokio::time::sleep(std::time::Duration::from_millis(500)) => (),
                changed = shutdown.changed() => if changed.is_err() { break; }
            }
        }
        let _guard = host.changes.lock().await;
        host.b1.lock().await.take();
        host.bluez.close().await;
    }

    pub(crate) async fn status(
        &self,
        dongles: Option<Arc<Params>>,
    ) -> Result<BluetoothStatus, Failure> {
        self.0.status(dongles).await
    }

    pub(crate) async fn change(
        &self,
        change: BluetoothChange,
        dongles: Option<Arc<Params>>,
    ) -> Result<BluetoothStatus, Failure> {
        if !self.writable() {
            return Err(Failure::Unavailable);
        }
        let host = self.0.clone();
        // Keep both halves of disconnect/forget together if the browser leaves mid-request.
        tokio::spawn(async move {
            let _guard = host.changes.try_lock().map_err(|_| Failure::Conflict)?;
            host.apply(change, dongles.clone()).await?;
            host.status(dongles).await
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

    async fn status(&self, dongles: Option<Arc<Params>>) -> Result<BluetoothStatus, Failure> {
        let mut status = self.radio_status().await?;
        status.b1 = self.b1.lock().await.clone();
        if let Some(params) = dongles {
            status.obd_address = self.files(move |_| Ok(params.obd_address().ok())).await?;
        }
        Ok(status)
    }

    async fn radio_status(&self) -> Result<BluetoothStatus, Failure> {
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
            b1: None,
            obd_address: None,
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

    async fn select_b1(&self, mac: String, register: bool) -> Result<(), Failure> {
        if self.b1.lock().await.is_none() {
            return Err(Failure::Unavailable);
        }
        if register {
            if !self.radio.enabled().await? {
                return Err(Failure::Unavailable);
            }
            let state = self.bluez.snapshot().await?;
            let mut matches = state.devices.iter().filter(|device| device.address == mac);
            let device = matches.next().ok_or(Failure::Missing)?;
            if matches.next().is_some() || !state.powered || state.pairing.is_some() {
                return Err(Failure::Conflict);
            }
            if device.b1 != Some(true) {
                return Err(Failure::Invalid);
            }
        }
        let mut snapshot = self.b1.lock().await;
        *snapshot = Some(
            self.files(move |files| files.select_b1(&mac, register))
                .await?,
        );
        self.describe(snapshot.as_mut());
        if let Some(board) = self.board.as_ref().filter(|_| register) {
            board.search();
        }
        Ok(())
    }

    fn describe(&self, status: Option<&mut B1Status>) {
        if let (Some(board), Some(status)) = (&self.board, status) {
            board.describe(status);
        }
    }

    async fn apply(
        &self,
        change: BluetoothChange,
        dongles: Option<Arc<Params>>,
    ) -> Result<(), Failure> {
        use BluetoothChange::*;
        match change {
            Radio { enabled } => {
                self.bluez.close().await;
                if !enabled {
                    self.files(Storage::stop_learning).await?;
                }
                self.radio.set(enabled).await
            }
            Dongle {
                previous,
                address: raw,
            } => {
                // Select the address only. obdd owns the BLE connection.
                let params = dongles.ok_or(Failure::Unavailable)?;
                let mac = if raw.is_empty() { raw } else { address(&raw)? };
                if !mac.is_empty()
                    && !self
                        .bluez
                        .snapshot()
                        .await?
                        .devices
                        .iter()
                        .any(|device| device.address == mac)
                {
                    return Err(Failure::Missing);
                }
                self.files(move |_| params.select_obd(&previous, &mac).map_err(Failure::from))
                    .await
            }
            Scan {} => self.bluez.scan().await,
            B1Register { address: raw } => self.select_b1(address(&raw)?, true).await,
            B1Forget { address: raw } => self.select_b1(address(&raw)?, false).await,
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
                self.files(move |files| {
                    files.forget(&mac)?;
                    if let Some(params) = dongles {
                        params.clear_obd_if_selected(&mac)?;
                        params.clear_car_if_selected(&mac)?;
                    }
                    Ok(())
                })
                .await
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
