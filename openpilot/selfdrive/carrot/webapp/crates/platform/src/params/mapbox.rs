use super::{
    Params, ReadError, WriteError,
    storage::{lock, replace, version},
};

const MAX_TOKEN: usize = 2048;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MapboxKey {
    Public,
    Secret,
}

impl MapboxKey {
    fn name(self) -> &'static str {
        match self {
            Self::Public => "MapboxPublicKey",
            Self::Secret => "MapboxSecretKey",
        }
    }

    pub fn accepts(self, value: &str) -> bool {
        (20..=MAX_TOKEN).contains(&value.len())
            && value.starts_with(self.prefix())
            && value.bytes().all(|b| b.is_ascii_graphic())
    }

    fn prefix(self) -> &'static str {
        match self {
            Self::Public => "pk.",
            Self::Secret => "sk.",
        }
    }
}

#[derive(Debug, PartialEq, Eq)]
pub struct MapboxStatus {
    pub configured: bool,
    pub masked: String,
    pub revision: String,
}

// Keep raw bytes distinct from the trimmed value used for display and validation.
// In particular, verifying a clear must read back an existing, zero-length file.
struct Stored {
    raw: Option<String>,
    revision: String,
}

impl Stored {
    fn token(&self) -> Option<&str> {
        self.raw.as_deref().map(str::trim).filter(|s| !s.is_empty())
    }

    fn status(self) -> MapboxStatus {
        let token = self.token();
        let masked = match token {
            None => String::new(),
            Some(s) if s.len() <= 3 || !s.bytes().all(|b| b.is_ascii_graphic()) => "…".into(),
            Some(s) if s.len() <= 12 => format!("{}…", &s[..3]),
            Some(s) => format!("{}…{}", &s[..8], &s[s.len() - 4..]),
        };
        MapboxStatus {
            configured: token.is_some(),
            masked,
            revision: self.revision,
        }
    }
}

impl Params {
    fn read_mapbox(&self, key: MapboxKey) -> Result<Stored, ReadError> {
        let (bytes, meta) = match self.value_with_metadata(key.name(), MAX_TOKEN as u64) {
            Ok(value) => value,
            Err(ReadError::MissingKey) => {
                return Ok(Stored {
                    raw: None,
                    revision: format!("missing-{}", key.name()),
                });
            }
            Err(error) => return Err(error),
        };
        Ok(Stored {
            revision: version(&meta, &bytes),
            raw: Some(String::from_utf8(bytes).map_err(|_| ReadError::Malformed)?),
        })
    }

    pub fn mapbox_status(&self, key: MapboxKey) -> Result<MapboxStatus, ReadError> {
        Ok(self.read_mapbox(key)?.status())
    }

    /// For validation only. Never log or serialize the returned value.
    pub fn mapbox_token(&self, key: MapboxKey) -> Result<Option<String>, ReadError> {
        Ok(self.read_mapbox(key)?.token().map(str::to_owned))
    }

    pub fn write_mapbox_token(
        &self,
        key: MapboxKey,
        expected: &str,
        value: Option<&str>,
    ) -> Result<MapboxStatus, WriteError> {
        if let Some(s) = value
            && !key.accepts(s)
        {
            return Err(WriteError::Forbidden);
        }
        let _guard = lock(&self.1)?;
        if self.read_mapbox(key)?.revision != expected {
            return Err(WriteError::Conflict);
        }
        let value = value.unwrap_or_default();
        replace(&self.1, &self.0, key.name(), value)?;
        let saved = self.read_mapbox(key)?;
        if saved.raw.as_deref() != Some(value) {
            return Err(WriteError::Unavailable);
        }
        Ok(saved.status())
    }
}
