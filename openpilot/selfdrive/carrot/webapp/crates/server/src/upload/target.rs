use super::transport::normalize;
use carrot_platform::{WebSettings, WriteError};
use carrot_protocol::{ErrorCode, upload::UploadTarget};
use sha2::{Digest, Sha256};
use std::path::Path;

/// This port's own receiver (tools/carrot_upload_server), as in rust/crates/web-upload.
/// Logs of this port must not land on the original project's servers.
pub(super) const DEFAULT_ORIGIN: &str = "https://lunabox.myqnapcloud.com:18443";
/// Defaults of the original project. A saved one reads as this port's default.
const LEGACY_ORIGINS: [&str; 3] = [
    "https://op.wjcloud.kr",
    "https://shind0.synology.me",
    "https://upload.shind0.synology.me",
];

/// Neither default is ever a choice of its own, so a device that switches back
/// to carrot-wip follows that branch's default again.
fn is_default(address: &str) -> bool {
    let address = address.trim().trim_end_matches('/');
    std::iter::once(DEFAULT_ORIGIN)
        .chain(LEGACY_ORIGINS)
        .any(|origin| address.eq_ignore_ascii_case(origin))
}

/// Only info may cross the API boundary. A private base path stays server-side.
pub(super) struct Target {
    pub address: String,
    pub info: UploadTarget,
}

fn managed_url(value: Option<&str>) -> Option<&str> {
    value.map(str::trim).filter(|url| !url.is_empty())
}

fn requested(address: &str) -> Result<Option<String>, ErrorCode> {
    if address.trim().is_empty() || is_default(address) {
        return Ok(None);
    }
    normalize(address)
        .map(Some)
        .ok_or(ErrorCode::InvalidRequest)
}

impl Target {
    pub(super) fn read(root: &Path, override_url: Option<&str>) -> Result<Self, ErrorCode> {
        let current = WebSettings::read_upload_target(root).map_err(|_| ErrorCode::Unavailable)?;
        Ok(Self::resolve(
            current.address,
            current.revision,
            managed_url(override_url),
        ))
    }

    fn resolve(stored: Option<String>, mut revision: String, managed: Option<&str>) -> Self {
        let stored = stored.filter(|address| !is_default(address));
        if let Some(url) = managed {
            let digest = Sha256::new().chain_update(&revision).chain_update(url);
            revision = format!("{:x}", digest.finalize());
        }
        // An invalid preference must remain replaceable. Never try a different
        // host when the selected address is malformed.
        let selected = managed.or(stored.as_deref()).unwrap_or(DEFAULT_ORIGIN);
        let address = normalize(selected).unwrap_or_default();
        let origin = address
            .split_once("://")
            .map(|(scheme, rest)| {
                let authority = rest.split_once('/').map_or(rest, |(host, _)| host);
                format!("{scheme}://{authority}")
            })
            .unwrap_or_default();
        Self {
            address,
            info: UploadTarget {
                origin,
                default_origin: DEFAULT_ORIGIN.into(),
                stored: stored.is_some(),
                managed: managed.is_some(),
                revision,
            },
        }
    }

    pub(super) fn save(
        root: &Path,
        override_url: Option<&str>,
        revision: &str,
        address: &str,
    ) -> Result<Self, ErrorCode> {
        if managed_url(override_url).is_some() {
            return Err(ErrorCode::Forbidden);
        }
        let requested = requested(address)?;
        let updated = WebSettings::save_upload_target(root, revision, requested.as_deref())
            .map_err(|error| match error {
                WriteError::Conflict => ErrorCode::Conflict,
                WriteError::Forbidden => ErrorCode::Forbidden,
                WriteError::Unavailable => ErrorCode::Unavailable,
            })?;
        Ok(Self::resolve(updated.address, updated.revision, None))
    }

    pub(super) fn for_test(&self, address: Option<&str>) -> Result<String, ErrorCode> {
        match address {
            Some(_) if self.info.managed => Err(ErrorCode::Forbidden),
            Some(value) => Ok(requested(value)?.unwrap_or_else(|| DEFAULT_ORIGIN.into())),
            None if self.address.is_empty() => Err(ErrorCode::InvalidRequest),
            None => Ok(self.address.clone()),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::fs;

    #[test]
    fn logs_never_go_to_the_original_project_by_default() {
        let dir =
            std::env::temp_dir().join(format!("upload-default-{}", getrandom::u64().unwrap()));
        fs::create_dir_all(dir.join("state")).unwrap();
        let file = dir.join("state/web_settings.json");
        assert!(DEFAULT_ORIGIN.contains("lunabox"));
        for saved in LEGACY_ORIGINS
            .into_iter()
            .chain(["https://UPLOAD.shind0.synology.me/"])
        {
            for key in ["web_upload_url", "toss_upload_url"] {
                fs::write(&file, format!(r#"{{"{key}":"{saved}"}}"#)).unwrap();
                let target = Target::read(&dir, None).unwrap();
                assert_eq!(target.address, DEFAULT_ORIGIN);
                assert!(!target.info.stored);
                assert_eq!(target.for_test(Some(saved)).unwrap(), DEFAULT_ORIGIN);
                let kept = Target::save(&dir, None, &target.info.revision, saved).unwrap();
                assert_eq!(kept.address, DEFAULT_ORIGIN);
                assert_eq!(fs::read_to_string(&file).unwrap(), "{}");
            }
        }
        fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn target_redacts_paths_and_requires_explicit_reset_of_invalid_addresses() {
        let dir = std::env::temp_dir().join(format!("upload-target-{}", getrandom::u64().unwrap()));
        fs::create_dir_all(dir.join("state")).unwrap();
        let file = dir.join("state/web_settings.json");
        let read = |override_url| Target::read(&dir, override_url).unwrap();
        let legacy = "https://legacy.invalid:8080/private";
        fs::write(
            &file,
            format!(r#"{{"web_upload_url":" ","toss_upload_url":"{legacy}/"}}"#),
        )
        .unwrap();
        let target = read(Some(" "));
        assert!(target.info.stored && !target.info.managed);
        assert_eq!(target.for_test(None).unwrap(), legacy);
        assert_eq!(target.info.origin, "https://legacy.invalid:8080");
        assert!(
            !serde_json::to_string(&target.info)
                .unwrap()
                .contains("private")
        );
        assert!(matches!(
            Target::save(&dir, None, &target.info.revision, "not a URL"),
            Err(ErrorCode::InvalidRequest)
        ));
        assert_eq!(read(None).info.revision, target.info.revision);

        let managed = read(Some("https://managed.invalid/base"));
        assert!(managed.info.stored && managed.info.managed);
        assert_eq!(managed.info.origin, "https://managed.invalid");
        assert_ne!(managed.info.revision, target.info.revision);
        assert_eq!(managed.for_test(Some("")), Err(ErrorCode::Forbidden));
        assert!(matches!(
            Target::save(&dir, Some(&managed.address), &managed.info.revision, ""),
            Err(ErrorCode::Forbidden)
        ));
        assert!(matches!(
            Target::save(&dir, None, &managed.info.revision, ""),
            Err(ErrorCode::Conflict)
        ));

        for bad in ["null", r#""https://user@invalid""#, r#""bad""#] {
            fs::write(
                &file,
                format!(r#"{{"web_upload_url":{bad},"toss_upload_url":"{legacy}"}}"#),
            )
            .unwrap();
            let invalid = read(None);
            assert!(invalid.info.stored && invalid.info.origin.is_empty());
            assert_eq!(invalid.for_test(None), Err(ErrorCode::InvalidRequest));
            assert_eq!(invalid.for_test(Some("")).unwrap(), DEFAULT_ORIGIN);
            let reset = Target::save(&dir, None, &invalid.info.revision, "").unwrap();
            assert_eq!(reset.address, DEFAULT_ORIGIN);
            assert!(!reset.info.stored);
            assert_eq!(fs::read_to_string(&file).unwrap(), "{}");
        }
        fs::remove_dir_all(dir).unwrap();
    }
}
