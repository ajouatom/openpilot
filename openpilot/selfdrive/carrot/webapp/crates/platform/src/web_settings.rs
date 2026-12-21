use crate::{Directory, ReadError};
use serde_json::{Map, Value};
use std::path::Path;

/// An immutable view. Unknown or private fields are never returned to a caller.
pub struct WebSettings(Map<String, Value>);

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum UploadKey {
    WebUploadUrl,
    TossUploadUrl,
}

/// Stored configuration only. No Debug/Serialize implementation or network access.
pub struct UploadUrl<'a> {
    pub key: UploadKey,
    pub value: &'a str,
}

impl WebSettings {
    /// Supply CARROT_DATA_DIR. Do not run the legacy startup migration on read.
    pub fn read(data_root: &Path) -> Result<Self, ReadError> {
        let state = Directory::open(data_root)?.child(Path::new("state"))?;
        let bytes = state.read("web_settings.json", 64 * 1024)?;
        match serde_json::from_slice(&bytes) {
            Ok(Value::Object(fields)) => Ok(Self(fields)),
            _ => Err(ReadError::Malformed),
        }
    }

    /// Preserve the distinction between an absent field and the default empty language.
    pub fn language(&self) -> Result<&'static str, ReadError> {
        let language = self.0.get("web_language").ok_or(ReadError::MissingKey)?;
        let text = language.as_str().ok_or(ReadError::Malformed)?;
        match text.trim().to_ascii_lowercase().as_str() {
            "" => Ok(""),
            "main_ko" => Ok("ko"),
            "main_en" => Ok("en"),
            "main_zh-chs" | "main_zh-cht" => Ok("zh"),
            other => ["ko", "en", "zh"]
                .into_iter()
                .find(|code| other.starts_with(*code))
                .ok_or(ReadError::Malformed),
        }
    }

    /// Match web_settings.py key precedence. Do not mask a corrupt current field
    /// with the alias, a migrated default, or an environment override.
    pub fn upload_url(&self) -> Result<UploadUrl<'_>, ReadError> {
        let (key, raw) = match self.0.get("web_upload_url") {
            Some(value) => (UploadKey::WebUploadUrl, value),
            None => (
                UploadKey::TossUploadUrl,
                self.0.get("toss_upload_url").ok_or(ReadError::MissingKey)?,
            ),
        };
        let value = raw
            .as_str()
            .ok_or(ReadError::Malformed)?
            .trim()
            .trim_end_matches('/');
        if !value.starts_with("https://") && !value.starts_with("http://") {
            return Err(ReadError::Malformed);
        }
        Ok(UploadUrl { key, value })
    }
}
