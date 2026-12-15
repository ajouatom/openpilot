//! Locally granted bearer permissions bound to one web origin. Port of the
//! grant store of carrot's `server/services/assistant_settings.py`.
use serde_json::{json, Value};
use sha2::{Digest, Sha256};
use std::{
    collections::BTreeMap,
    path::{Path, PathBuf},
};

#[derive(Debug, thiserror::Error)]
pub enum Fault {
    #[error("{0}")]
    Permission(String),
    #[error("{0}")]
    Invalid(String),
}

pub fn invalid(text: &str) -> Fault {
    Fault::Invalid(text.into())
}

/// `secrets.token_urlsafe(32)`.
pub fn token() -> Result<String, Fault> {
    let source = std::fs::File::open("/dev/urandom")
        .map_err(|_| invalid("Unable to generate a voice credential"))?;
    read_token(source)
}

fn read_token(mut source: impl std::io::Read) -> Result<String, Fault> {
    use base64::{engine::general_purpose::URL_SAFE_NO_PAD, Engine};

    let mut bytes = [0; 32];
    source
        .read_exact(&mut bytes)
        .map_err(|_| invalid("Unable to generate a voice credential"))?;
    Ok(URL_SAFE_NO_PAD.encode(bytes))
}

pub fn identity(text: &str) -> bool {
    text.len() == 43
        && text
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || b == b'_' || b == b'-')
}

pub fn digest(token: &str) -> String {
    hex::encode(Sha256::digest(token.as_bytes()))
}

pub struct Permissions {
    path: PathBuf,
    pub grants: BTreeMap<String, String>,
}

impl Permissions {
    pub fn load(path: &Path) -> Result<Self, Fault> {
        let saved: Value = match std::fs::read(path) {
            Ok(bytes) => serde_json::from_slice(&bytes)
                .map_err(|_| invalid("Invalid voice permission store"))?,
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => {
                json!({"version": 1, "grants": {}})
            }
            Err(e) => return Err(Fault::Invalid(e.to_string())),
        };
        let grants = saved.get("grants").and_then(Value::as_object);
        if saved.get("version") != Some(&json!(1)) || grants.is_none_or(|g| g.len() > 100) {
            return Err(invalid("Invalid voice permission store"));
        }
        let mut result = BTreeMap::new();
        for (digest, origin) in grants.into_iter().flatten() {
            let Some(origin) = origin.as_str() else {
                return Err(invalid("Invalid voice permission store"));
            };
            if digest.len() != 64
                || !digest
                    .bytes()
                    .all(|b| b.is_ascii_digit() || (b'a'..=b'f').contains(&b))
            {
                return Err(invalid("Invalid voice permission store"));
            }
            result.insert(digest.clone(), origin.to_owned());
        }
        Ok(Self {
            path: path.to_owned(),
            grants: result,
        })
    }

    pub fn save(&mut self, grants: BTreeMap<String, String>) -> Result<(), Fault> {
        #[derive(serde::Serialize)]
        struct Store<'a> {
            version: u8,
            grants: &'a BTreeMap<String, String>,
        }

        let io = |e: std::io::Error| Fault::Invalid(e.to_string());
        let parent = self
            .path
            .parent()
            .filter(|p| !p.as_os_str().is_empty())
            .unwrap_or_else(|| Path::new("."));
        std::fs::create_dir_all(parent).map_err(io)?;
        let mut file = tempfile::NamedTempFile::new_in(parent).map_err(io)?;
        serde_json::to_writer(
            &mut file,
            &Store {
                version: 1,
                grants: &grants,
            },
        )
        .map_err(|_| invalid("Unable to save voice permissions"))?;
        file.as_file().sync_all().map_err(io)?;
        file.persist(&self.path).map_err(|e| io(e.error))?;
        self.grants = grants;
        Ok(())
    }

    pub fn enable(&mut self, origin: &str, stationary: bool) -> Result<String, Fault> {
        if !stationary {
            return Err(invalid(
                "Stop and disengage before enabling voice setting access",
            ));
        }
        if self.grants.len() >= 100 {
            return Err(invalid("Voice permission capacity reached"));
        }
        let token = token()?;
        let mut grants = self.grants.clone();
        grants.insert(digest(&token), origin.to_owned());
        self.save(grants)?;
        Ok(token)
    }

    pub fn authorize(&self, token: &str, origin: &str) -> Result<String, Fault> {
        let digest = digest(token);
        if self.grants.get(&digest).map(String::as_str) != Some(origin) {
            return Err(Fault::Permission(
                "Enable setting access in this Carrot Web connection first".into(),
            ));
        }
        Ok(digest)
    }

    pub fn revoke(&mut self, token: &str, origin: &str) -> Result<String, Fault> {
        let digest = self.authorize(token, origin)?;
        let mut grants = self.grants.clone();
        grants.remove(&digest);
        self.save(grants)?;
        Ok(digest)
    }
}

#[cfg(test)]
mod tests {
    use super::{identity, read_token, Fault, Permissions};
    use std::os::unix::fs::PermissionsExt;

    #[test]
    fn token_requires_all_random_bytes() {
        for length in [0, 1, 31] {
            assert!(read_token(&[0_u8; 32][..length]).is_err());
        }
        let value = read_token(&[0xff_u8; 32][..]).unwrap();
        assert!(identity(&value));
        assert!(!value.contains('='));
    }

    #[test]
    fn private_grants_survive_reload_and_leave_sibling_files_alone() -> Result<(), Fault> {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("voice.json");
        let other = path.with_extension("tmp");
        std::fs::write(&other, b"unrelated").unwrap();
        let mut store = Permissions::load(&path)?;
        let origin = "test";
        assert!(store.enable(origin, false).is_err());
        let token = store.enable(origin, true)?;
        let mut loaded = Permissions::load(&path)?;
        assert!(loaded.authorize(&token, origin).is_ok());
        assert!(loaded.authorize(&token, "other").is_err());
        assert_eq!(path.metadata().unwrap().permissions().mode() & 0o077, 0);
        loaded.revoke(&token, origin)?;
        assert!(Permissions::load(&path)?.authorize(&token, origin).is_err());
        assert_eq!(std::fs::read(other).unwrap().as_slice(), b"unrelated");
        Ok(())
    }
}
