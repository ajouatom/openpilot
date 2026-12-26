use super::{Params, valid_setting_text};

impl Params {
    fn popular_text(&self, key: &str, limit: u64) -> Option<String> {
        let bytes = self.value(key, limit).ok()?;
        let text = std::str::from_utf8(&bytes).ok()?.trim();
        valid_setting_text(text).then(|| text.to_owned())
    }

    pub fn popular_car(&self) -> Option<String> {
        let car = self.popular_text("CarSelected3", 256)?;
        (!matches!(car.to_ascii_lowercase().as_str(), "mock" | "none" | "null")).then_some(car)
    }

    /// Dongle ID and hardware serial, without registration placeholders.
    pub fn upload_identifiers(&self) -> [Option<String>; 2] {
        ["DongleId", "HardwareSerial"].map(|key| {
            self.popular_text(key, 128).filter(|id| {
                !matches!(
                    id.to_ascii_lowercase().as_str(),
                    "unknown" | "none" | "null" | "unregistereddevice"
                )
            })
        })
    }

    /// Upload-only metadata. Never fall back to a hostname or a shared ID.
    pub fn popular_device_id(&self) -> Option<String> {
        self.upload_identifiers().into_iter().flatten().next()
    }

    pub fn popular_commit(&self) -> Option<String> {
        self.popular_text("GitCommit", 64)
            .filter(|hash| hash.bytes().all(|b| b.is_ascii_hexdigit()))
    }

    pub fn popular_repo(&self) -> Option<(String, String)> {
        public_repo(&self.popular_text("GitRemote", 2048)?)
    }

    /// Apply the same public repository filter to a saved profile's remote.
    pub fn public_repo(remote: &str) -> Option<(String, String)> {
        public_repo(remote)
    }
}

/// Rebuild the public GitHub URL from two validated path components. Never
/// expose GitRemote itself, which may include credentials, query or fragment.
fn public_repo(remote: &str) -> Option<(String, String)> {
    let remote = remote.split(['?', '#']).next()?;
    let path = if let Some(path) = remote.strip_prefix("git@github.com:") {
        path
    } else {
        let normalized = ["https://", "http://", "ssh://", "git://"]
            .into_iter()
            .find_map(|prefix| remote.strip_prefix(prefix))
            .unwrap_or(remote);
        let (authority, path) = normalized.split_once('/')?;
        if !authority
            .rsplit('@')
            .next()?
            .eq_ignore_ascii_case("github.com")
        {
            return None;
        }
        path
    };
    let path = path.trim_end_matches('/');
    let id = path.strip_suffix(".git").unwrap_or(path);
    let (owner, repo) = id.split_once('/')?;
    if id.len() > 128
        || ![owner, repo].iter().all(|part| {
            !matches!(*part, "" | "." | "..")
                && part
                    .bytes()
                    .all(|b| b.is_ascii_alphanumeric() || b"._-".contains(&b))
        })
    {
        return None;
    }
    Some((id.to_owned(), format!("https://github.com/{id}")))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_public_repository_components_survive() {
        for remote in [
            "https://user:example@github.com/demo/project.git?secret=x#fragment",
            "git@github.com:demo/project.git",
            "ssh://git@github.com/demo/project",
            "github.com/demo/project/",
        ] {
            assert_eq!(
                public_repo(remote),
                Some((
                    "demo/project".into(),
                    "https://github.com/demo/project".into()
                ))
            );
        }
        for remote in [
            "https://github.com@example.invalid/demo/project.git",
            "https://github.com/demo/extra/project",
            "https://github.com/../project",
            "file:///home/demo/project",
        ] {
            assert_eq!(public_repo(remote), None);
        }
    }
}
