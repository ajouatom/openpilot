//! Remote configuration only. No endpoint can inject a button event.
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(deny_unknown_fields)]
pub struct RemoteGestures {
    pub double: bool,
    pub long: bool,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(deny_unknown_fields)]
pub struct RemoteConfig {
    pub name: String,
    pub profile: String,
    pub enabled: bool,
    pub gestures: RemoteGestures,
    pub mapping: BTreeMap<String, String>,
}

#[derive(Clone, Debug, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct RemoteDevice {
    pub address: String,
    pub name: String,
    /// Only advertised for devices with the Carrot-B1 name and GATT service.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub b1: Option<bool>,
    pub paired: bool,
    pub connected: bool,
    #[cfg_attr(feature = "openapi", schema(required = true))]
    pub battery: Option<u8>,
    #[cfg_attr(feature = "openapi", schema(required = true))]
    pub config: Option<RemoteConfig>,
}

/// Indicator lights as last reported by the board.
#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct B1Lamps {
    pub left: bool,
    pub right: bool,
}

#[derive(Clone, Debug, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct B1Status {
    /// Proven enrollment, distinct from a pending discovery selection.
    #[cfg_attr(feature = "openapi", schema(required = true))]
    pub address: Option<String>,
    #[cfg_attr(feature = "openapi", schema(required = true))]
    pub selected: Option<String>,
    pub state: String,
    /// Live check while the controller runs, otherwise the last receipt for the enrolled MAC.
    pub firmware: String,
    /// Absent unless a fresh board report includes them.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub lamps: Option<B1Lamps>,
}

#[derive(Clone, Debug, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct PairPrompt {
    pub id: String,
    /// confirm, service, pin, passkey or display.
    pub kind: String,
    pub value: String,
}

#[derive(Debug, Default, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct BluetoothStatus {
    /// The persisted radio setting and actual adapter readiness can differ.
    pub enabled: bool,
    pub available: bool,
    pub discovering: bool,
    pub devices: Vec<RemoteDevice>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub b1: Option<B1Status>,
    /// Present only when the host supports selecting an OBD dongle. Empty means none selected.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub obd_address: Option<String>,
    #[cfg_attr(feature = "openapi", schema(required = true))]
    pub pairing: Option<String>,
    #[cfg_attr(feature = "openapi", schema(required = true))]
    pub prompt: Option<PairPrompt>,
    #[cfg_attr(feature = "openapi", schema(required = true))]
    pub failed: Option<String>,
    #[cfg_attr(feature = "openapi", schema(required = true))]
    pub learning: Option<String>,
    #[cfg_attr(feature = "openapi", schema(required = true))]
    pub button: Option<String>,
}

#[derive(Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(tag = "action", rename_all = "snake_case", deny_unknown_fields)]
pub enum BluetoothChange {
    Radio {
        enabled: bool,
    },
    Scan {},
    B1Register {
        address: String,
    },
    B1Forget {
        address: String,
    },
    Dongle {
        previous: String,
        address: String,
    },
    Pair {
        address: String,
    },
    Cancel {
        address: String,
    },
    Answer {
        id: String,
        value: String,
    },
    Connect {
        address: String,
    },
    Disconnect {
        address: String,
    },
    Forget {
        address: String,
    },
    Save {
        address: String,
        config: RemoteConfig,
    },
    Learn {
        address: String,
        enabled: bool,
    },
}
