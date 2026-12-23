//! Account pairing and the existing Android address-change protocol.
pub mod execution;
pub mod permission;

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
