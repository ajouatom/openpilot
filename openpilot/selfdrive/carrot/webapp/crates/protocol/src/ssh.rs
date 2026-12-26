//! The browser confirms a fingerprint list. It never supplies or receives the key file.
use serde::{Deserialize, Serialize};

#[derive(Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct SshFingerprint {
    pub kind: String,
    pub fingerprint: String,
}

#[derive(Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct SshKeyStatus {
    pub username: String,
    pub configured: bool,
    pub key_count: usize,
    pub fingerprints: Vec<SshFingerprint>,
    /// Modification time of the actual key file, in Unix milliseconds.
    #[cfg_attr(feature = "openapi", schema(required = true))]
    pub updated_at: Option<u64>,
    pub revision: String,
}

#[derive(Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(deny_unknown_fields)]
pub struct SshKeyLookup {
    pub username: String,
}

#[derive(Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct SshKeyPreview {
    pub username: String,
    pub key_count: usize,
    pub fingerprints: Vec<SshFingerprint>,
    /// Identifies the exact account and canonical public keys shown for confirmation.
    pub digest: String,
}

#[derive(Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(tag = "action", rename_all = "snake_case", deny_unknown_fields)]
pub enum SshKeyChange {
    Save {
        username: String,
        digest: String,
        expected: String,
    },
    Remove {
        expected: String,
    },
}
