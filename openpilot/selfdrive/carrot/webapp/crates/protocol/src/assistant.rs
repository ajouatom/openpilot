//! Account pairing and the existing Android address-change protocol.
pub mod execution;
pub mod permission;

use execution::AssistantResult;
use permission::{AssistantBlock, AssistantCommand};
use serde::{Deserialize, Deserializer, Serialize, de};
use std::collections::BTreeMap;
use std::fmt;

// A duplicate role must not silently replace a credential supplied earlier in the request.
fn roles<'de, D: Deserializer<'de>>(deserializer: D) -> Result<BTreeMap<String, String>, D::Error> {
    struct Roles;
    impl<'de> de::Visitor<'de> for Roles {
        type Value = BTreeMap<String, String>;

        fn expecting(&self, f: &mut fmt::Formatter) -> fmt::Result {
            f.write_str("a map of distinct assistant roles")
        }

        fn visit_map<M: de::MapAccess<'de>>(self, mut map: M) -> Result<Self::Value, M::Error> {
            let mut values = BTreeMap::new();
            while let Some((role, value)) = map.next_entry()? {
                if values.insert(role, value).is_some() || values.len() > 4 {
                    return Err(de::Error::custom("invalid assistant roles"));
                }
            }
            Ok(values)
        }
    }
    deserializer.deserialize_map(Roles)
}

#[derive(Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(tag = "action", rename_all = "snake_case", deny_unknown_fields)]
pub enum AssistantRequest {
    Create,
    Code {
        browser_token: String,
    },
    Inspect {
        browser_token: String,
    },
    Disconnect {
        browser_token: String,
        /// Local grants only. Never include these in the relay request.
        #[serde(default, deserialize_with = "roles")]
        credentials: BTreeMap<String, String>,
    },
    /// Take the waiting requests. Only a visible page asks, and it answers each one once.
    Poll {
        browser_token: String,
    },
    Acknowledge {
        browser_token: String,
        id: String,
        receipt: AssistantReceipt,
    },
}

/// What became of one waiting request. The host turns this into the relay's own format.
#[derive(Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(tag = "channel", rename_all = "snake_case", deny_unknown_fields)]
pub enum AssistantReceipt {
    Screen { opened: bool },
    Settings { outcome: AssistantOutcome },
    Tools { outcome: AssistantOutcome },
}

#[derive(Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(tag = "status", rename_all = "snake_case", deny_unknown_fields)]
pub enum AssistantOutcome {
    Result {
        result: AssistantResult,
    },
    Blocked {
        reason: AssistantBlock,
    },
    /// This browser has no permission for the role.
    Denied,
    Unverified,
}

#[derive(Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct AssistantScreen {
    pub id: String,
    pub name: String,
    pub expires_at: u64,
}

/// Expiry times use Unix milliseconds, matching the browser and the account bridge.
#[derive(Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(tag = "status", rename_all = "snake_case")]
pub enum AssistantReply {
    Created {
        browser_token: String,
        expires_at: u64,
    },
    Code {
        account_code: String,
        expires_at: u64,
    },
    Pending {
        label: String,
        expires_at: u64,
    },
    Screen {
        label: String,
    },
    Linked {
        label: String,
    },
    Expired,
    Disconnected,
    Commands {
        #[serde(skip_serializing_if = "Option::is_none")]
        screen: Option<AssistantScreen>,
        #[serde(skip_serializing_if = "Option::is_none")]
        settings: Option<Box<AssistantCommand>>,
        #[serde(skip_serializing_if = "Option::is_none")]
        tools: Option<Box<AssistantCommand>>,
        /// The host already refused a driving request. The page only mentions it.
        drive_refused: bool,
    },
    Acknowledged,
}

#[derive(Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(deny_unknown_fields)]
pub struct ProofRequest {
    pub previous_origin: String,
    pub nonce: String,
    #[serde(deserialize_with = "roles")]
    pub identifiers: BTreeMap<String, String>,
}

#[derive(Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct ProofReply {
    pub ok: bool,
    pub proofs: BTreeMap<String, String>,
}

#[derive(Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(deny_unknown_fields)]
pub struct MoveRequest {
    pub previous_origin: String,
    #[serde(deserialize_with = "roles")]
    pub credentials: BTreeMap<String, String>,
}

#[derive(Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct MoveReply {
    pub ok: bool,
    pub moved: Vec<String>,
}
