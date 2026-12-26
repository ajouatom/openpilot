//! GitHub public records go to Params, only fingerprints go to the client.
use base64::{
    Engine,
    engine::general_purpose::{STANDARD, STANDARD_NO_PAD},
};
use carrot_platform::{Params, SshKeys};
use carrot_protocol::ssh::{SshFingerprint, SshKeyPreview, SshKeyStatus};
use sha2::{Digest, Sha256};
use std::collections::HashSet;

pub(crate) struct Candidate {
    pub preview: SshKeyPreview,
    pub records: String,
}

#[derive(Debug, PartialEq, Eq)]
pub(crate) enum InvalidKeys {
    Empty,
    Malformed,
}

// SSH binary string. Check the declared lengths before slicing. The device's
// SSH implementation is responsible for public key and signature verification.
fn field<'a>(bytes: &mut &'a [u8]) -> Option<&'a [u8]> {
    let (len, rest) = bytes.split_at_checked(4)?;
    let (value, tail) = rest.split_at_checked(u32::from_be_bytes(len.try_into().ok()?) as usize)?;
    *bytes = tail;
    Some(value)
}

fn valid_record(kind: &str, mut wire: &[u8]) -> Option<()> {
    if field(&mut wire)? != kind.as_bytes() {
        return None;
    }
    let valid = match kind {
        "ssh-ed25519" | "sk-ssh-ed25519@openssh.com" => field(&mut wire)?.len() == 32,
        "ssh-rsa" => {
            let positive = |n: &[u8]| matches!(n, [1..=127, ..] | [0, 128..=255, ..]);
            positive(field(&mut wire)?) && positive(field(&mut wire)?)
        }
        "ecdsa-sha2-nistp256"
        | "sk-ecdsa-sha2-nistp256@openssh.com"
        | "ecdsa-sha2-nistp384"
        | "ecdsa-sha2-nistp521" => {
            let curve = field(&mut wire)?;
            let point = field(&mut wire)?;
            let (name, len) = match kind {
                "ecdsa-sha2-nistp384" => ("nistp384", 97),
                "ecdsa-sha2-nistp521" => ("nistp521", 133),
                _ => ("nistp256", 65),
            };
            curve == name.as_bytes() && point.len() == len && point[0] == 4
        }
        _ => false,
    };
    if !valid || (kind.starts_with("sk-") && field(&mut wire)?.is_empty()) {
        return None;
    }
    wire.is_empty().then_some(())
}

fn parse(line: &str) -> Option<(String, SshFingerprint)> {
    let mut parts = line.split_ascii_whitespace();
    let kind = parts.next()?;
    let data = parts.next()?;
    let wire = STANDARD
        .decode(data)
        .or_else(|_| STANDARD_NO_PAD.decode(data))
        .ok()?;
    valid_record(kind, &wire)?;
    let fingerprint = format!("SHA256:{}", STANDARD_NO_PAD.encode(Sha256::digest(&wire)));
    // Trailing comments are metadata and never enter the stored file.
    Some((
        format!("{kind} {}", STANDARD.encode(&wire)),
        SshFingerprint {
            kind: kind.strip_prefix("ssh-").unwrap_or(kind).into(),
            fingerprint,
        },
    ))
}

pub(crate) fn status(stored: SshKeys) -> SshKeyStatus {
    // Native and recovery keys may not have a GitHub account. Keep removal
    // available even when a legacy file has an unrecognized public key type.
    let fingerprints: Vec<_> = stored
        .keys
        .lines()
        .filter_map(|line| parse(line).map(|(_, fp)| fp))
        .collect();
    let username = stored.username.trim();
    SshKeyStatus {
        configured: stored.updated_at.is_some()
            || !stored.keys.is_empty()
            || !stored.username.is_empty(),
        username: if Params::valid_github_username(username) {
            username.to_owned()
        } else {
            String::new()
        },
        key_count: fingerprints.len(),
        fingerprints,
        updated_at: stored.updated_at,
        revision: stored.revision,
    }
}

pub(crate) fn candidate(username: String, response: &[u8]) -> Result<Candidate, InvalidKeys> {
    if response.len() > Params::SSH_KEYS_LIMIT {
        return Err(InvalidKeys::Malformed);
    }
    let text = std::str::from_utf8(response).map_err(|_| InvalidKeys::Malformed)?;
    let mut records = String::new();
    let mut fingerprints = Vec::new();
    let mut seen = HashSet::new();
    for line in text.lines().filter(|s| !s.trim().is_empty()) {
        // Reject the whole response if even one record is malformed. A partial
        // replacement could silently drop a working login.
        let (record, fp) = parse(line).ok_or(InvalidKeys::Malformed)?;
        if seen.insert(fp.fingerprint.clone()) {
            if !records.is_empty() {
                records.push('\n');
            }
            records.push_str(&record);
            fingerprints.push(fp);
        }
    }
    if fingerprints.is_empty() {
        return Err(InvalidKeys::Empty);
    }
    if records.len() > Params::SSH_KEYS_LIMIT {
        return Err(InvalidKeys::Malformed);
    }
    let digest = Sha256::new()
        .chain_update(&username)
        .chain_update(b"\n")
        .chain_update(&records)
        .finalize();
    let preview = SshKeyPreview {
        username,
        key_count: fingerprints.len(),
        fingerprints,
        digest: STANDARD_NO_PAD.encode(digest),
    };
    Ok(Candidate { preview, records })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn record(kind: &str, fields: &[&[u8]]) -> String {
        let mut wire = Vec::new();
        for field in std::iter::once(kind.as_bytes()).chain(fields.iter().copied()) {
            wire.extend_from_slice(&(field.len() as u32).to_be_bytes());
            wire.extend_from_slice(field);
        }
        format!("{kind} {}", STANDARD.encode(wire))
    }

    #[test]
    fn accepts_legacy_key_shapes_and_binds_the_preview_to_the_account() {
        let lines = [
            record("ssh-ed25519", &[&[1; 32]]),
            record("ssh-rsa", &[&[1, 0, 1], &[1; 256]]),
            record("ecdsa-sha2-nistp256", &[b"nistp256", &[4; 65]]),
            record("ecdsa-sha2-nistp384", &[b"nistp384", &[4; 97]]),
            record("ecdsa-sha2-nistp521", &[b"nistp521", &[4; 133]]),
            record("sk-ssh-ed25519@openssh.com", &[&[1; 32], b"ssh:"]),
            record(
                "sk-ecdsa-sha2-nistp256@openssh.com",
                &[b"nistp256", &[4; 65], b"ssh:"],
            ),
        ]
        .join("\n");
        let for_user = |name: &str| candidate(name.into(), lines.as_bytes()).unwrap().preview;
        assert_eq!(for_user("a").key_count, 7);
        assert_ne!(for_user("a").digest, for_user("b").digest);
    }

    #[test]
    fn invalid_legacy_account_is_not_echoed_or_required_for_removal() {
        let stored = status(SshKeys {
            username: "unexpected\ncontent".into(),
            keys: record("ssh-ed25519", &[&[1; 32]]),
            revision: "v1".into(),
            updated_at: None,
        });
        assert!(stored.configured);
        assert!(stored.username.is_empty());
        assert_eq!(stored.key_count, 1);
    }

    #[test]
    fn malformed_or_mixed_response_is_never_partially_imported() {
        let key = record("ssh-ed25519", &[&[1; 32]]);
        for bad in [
            format!("command=invalid {key}"),
            key.replace("ssh-ed25519", "ssh-rsa"),
            record("ssh-ed25519", &[&[1; 31]]),
            record("ssh-ed25519", &[&[1; 32], b"extra"]),
            record("sk-ssh-ed25519@openssh.com", &[&[1; 32]]),
            record("ssh-dss", &[&[0; 32]]),
            "ssh-ed25519 /////w==".into(),
        ] {
            assert!(matches!(
                candidate("test".into(), format!("{key}\n{bad}").as_bytes()),
                Err(InvalidKeys::Malformed)
            ));
        }
    }
}
