//! Local role grants, including Android restoration after a LAN address change.
use super::{Role, valid_token};
#[cfg(any(target_os = "linux", test))]
use base64::{Engine, engine::general_purpose::URL_SAFE_NO_PAD};
use carrot_platform::{StateFile, StateFiles};
use carrot_protocol::ErrorCode::{self, Forbidden, InvalidRequest, Unavailable};
use carrot_protocol::assistant::{MoveReply, MoveRequest, ProofReply, ProofRequest};
use ring::hmac;
use sha2::{Digest, Sha256};
use std::collections::BTreeMap;
use std::fmt::Write;
use std::net::Ipv4Addr;
use std::path::Path;
use subtle::ConstantTimeEq;

#[cfg(test)]
mod tests;

type Grants = BTreeMap<String, String>;
const MAX_GRANTS: usize = 100;

impl Role {
    fn from_name(name: &str) -> Option<Self> {
        match name {
            "settings" => Some(Self::Settings),
            "drive" => Some(Self::Drive),
            "tools" => Some(Self::Tools),
            _ => None,
        }
    }

    fn store(self) -> StateFile {
        match self {
            Self::Settings => StateFile::AssistantSettingsGrants,
            Self::Drive => StateFile::AssistantDriveGrants,
            Self::Tools => StateFile::AssistantToolsGrants,
        }
    }
}

// Match ConnectionPolicy.origin and DiscoveryPolicy.local, including link-local IPv4.
pub(crate) fn local_origin(value: &str) -> bool {
    value
        .strip_prefix("http://")
        .and_then(|s| s.strip_suffix(":7000"))
        .and_then(|s| s.parse::<Ipv4Addr>().ok())
        .is_some_and(|ip| ip.is_private() || ip.is_link_local())
}

fn hex_digest(value: &str) -> bool {
    value.len() == 64
        && value
            .bytes()
            .all(|b| b.is_ascii_digit() || matches!(b, b'a'..=b'f'))
}

pub(super) fn digest(value: &str) -> String {
    format!("{:x}", Sha256::digest(value.as_bytes()))
}

fn read_grants(files: &StateFiles, file: StateFile) -> Result<Grants, ErrorCode> {
    let Some(bytes) = files.read(file).map_err(|_| Unavailable)? else {
        return Ok(Grants::new());
    };
    // Reject duplicate fields at both levels before interpreting or rewriting a grant.
    let saved = StateFiles::decode_fields(&bytes).map_err(|_| Unavailable)?;
    if saved.len() != 2 || saved.get("version").is_none_or(|v| v.get() != "1") {
        return Err(Unavailable);
    }
    let raw = saved.get("grants").ok_or(Unavailable)?;
    let entries = StateFiles::decode_fields(raw.get().as_bytes()).map_err(|_| Unavailable)?;
    if entries.len() > MAX_GRANTS {
        return Err(Unavailable);
    }
    let mut grants = Grants::new();
    for (owner, bound) in entries {
        if !hex_digest(&owner) {
            return Err(Unavailable);
        }
        grants.insert(
            owner,
            serde_json::from_str(bound.get()).map_err(|_| Unavailable)?,
        );
    }
    Ok(grants)
}

fn encode(grants: Grants) -> Result<Vec<u8>, ErrorCode> {
    serde_json::to_vec(&serde_json::json!({"version": 1, "grants": grants}))
        .map_err(|_| Unavailable)
}

#[cfg(any(target_os = "linux", test))]
pub(super) fn random_id() -> Result<String, ErrorCode> {
    let mut bytes = [0; 32];
    getrandom::fill(&mut bytes).map_err(|_| Unavailable)?;
    Ok(URL_SAFE_NO_PAD.encode(bytes))
}

#[cfg(any(target_os = "linux", test))]
pub(super) fn issue(
    root: &Path,
    origin: &str,
    role: Role,
    check: impl FnOnce() -> Result<(), ErrorCode>,
) -> Result<String, ErrorCode> {
    let files = StateFiles::open(root).map_err(|_| Unavailable)?;
    let file = role.store();
    let mut grants = read_grants(&files, file)?;
    // Browsers that lost their token never revoke it. The ones still in use enable again.
    if grants.len() == MAX_GRANTS {
        grants.clear();
    }
    let token = random_id()?;
    if grants.insert(digest(&token), origin.to_owned()).is_some() {
        return Err(Unavailable);
    }
    // The store lock can take longer than the lifetime of a runtime sample.
    check()?;
    files
        .write(file, &encode(grants)?)
        .map_err(|_| Unavailable)?;
    Ok(token)
}

#[cfg(any(target_os = "linux", test))]
pub(super) fn authorized(
    root: &Path,
    origin: &str,
    role: Role,
    token: &str,
) -> Result<bool, ErrorCode> {
    if !valid_token(token) {
        return Err(InvalidRequest);
    }
    bound(root, origin, role, &digest(token))
}

#[cfg(any(target_os = "linux", test))]
pub(super) fn bound(root: &Path, origin: &str, role: Role, owner: &str) -> Result<bool, ErrorCode> {
    let files = StateFiles::open(root).map_err(|_| Unavailable)?;
    let grants = read_grants(&files, role.store())?;
    Ok(grants.get(owner).is_some_and(|bound| bound == origin))
}

#[cfg(any(target_os = "linux", test))]
pub(super) fn disable(root: &Path, origin: &str, role: Role, token: &str) -> Result<(), ErrorCode> {
    if !valid_token(token) {
        return Err(InvalidRequest);
    }
    update(root, origin, &[(role, token)], Change::Revoke)
}

pub(crate) fn proof(
    root: &Path,
    origin: &str,
    input: ProofRequest,
) -> Result<ProofReply, ErrorCode> {
    if !local_origin(origin)
        || !local_origin(&input.previous_origin)
        || !valid_token(&input.nonce)
        || input.identifiers.len() > 4
    {
        return Err(InvalidRequest);
    }
    let files = StateFiles::open(root).map_err(|_| Unavailable)?;
    let message = format!("{}\n{}\n{origin}", input.nonce, input.previous_origin);
    let mut proofs = BTreeMap::new();
    for (role, identifier) in input.identifiers {
        let Some(grant_role) = Role::from_name(&role).filter(|_| hex_digest(&identifier)) else {
            continue;
        };
        for (owner, bound) in read_grants(&files, grant_role.store())? {
            if (bound == input.previous_origin || bound == origin)
                && bool::from(digest(&owner).as_bytes().ct_eq(identifier.as_bytes()))
            {
                // Android uses the ASCII hex digest as the HMAC key.
                let key = hmac::Key::new(hmac::HMAC_SHA256, owner.as_bytes());
                let tag = hmac::sign(&key, message.as_bytes());
                let mut encoded = String::with_capacity(64);
                for byte in tag.as_ref() {
                    write!(encoded, "{byte:02x}").expect("writing to a String cannot fail");
                }
                proofs.insert(role, encoded);
                break;
            }
        }
    }
    Ok(ProofReply { ok: true, proofs })
}

enum Change<'a> {
    Move { previous: &'a str },
    Revoke,
}

pub(super) fn named_credentials(
    credentials: &BTreeMap<String, String>,
) -> Result<Vec<(Role, &str)>, ErrorCode> {
    credentials
        .iter()
        .map(|(name, token)| {
            let role = Role::from_name(name)
                .filter(|_| valid_token(token))
                .ok_or(Forbidden)?;
            Ok((role, token.as_str()))
        })
        .collect()
}

fn update(
    root: &Path,
    origin: &str,
    credentials: &[(Role, &str)],
    change: Change<'_>,
) -> Result<(), ErrorCode> {
    let files = StateFiles::open(root).map_err(|_| Unavailable)?;
    let mut changes = Vec::new();
    let mut drive_owner = None;
    for &(role, credential) in credentials {
        let file = role.store();
        let mut grants = read_grants(&files, file)?;
        let owner = digest(credential);
        match change {
            Change::Move { previous } => {
                let bound = grants.get_mut(&owner).ok_or(Forbidden)?;
                if bound == origin {
                    continue;
                }
                if bound != previous {
                    return Err(Forbidden);
                }
                *bound = origin.to_owned();
            }
            Change::Revoke => {
                if grants.get(&owner).is_none_or(|bound| bound != origin) {
                    continue;
                }
                grants.remove(&owner);
            }
        }
        if role == Role::Drive {
            drive_owner = Some(owner);
        }
        changes.push((file, encode(grants)?));
    }

    // Hold the state lock across validation and every atomic replacement. If a
    // later write fails, retry accepts either binding and skips completed files.
    if let Some(owner) = drive_owner
        && root == Path::new("/data/carrot")
    {
        cancel_pending(Path::new("/dev/shm/carrot-assistant-lane"), &owner)?;
    }
    for (file, bytes) in changes {
        files.write(file, &bytes).map_err(|_| Unavailable)?;
    }
    Ok(())
}

pub(crate) fn move_grants(
    root: &Path,
    origin: &str,
    input: MoveRequest,
) -> Result<MoveReply, ErrorCode> {
    if !local_origin(origin)
        || !local_origin(&input.previous_origin)
        || !(1..=4).contains(&input.credentials.len())
    {
        return Err(InvalidRequest);
    }
    update(
        root,
        origin,
        &named_credentials(&input.credentials)?,
        Change::Move {
            previous: &input.previous_origin,
        },
    )?;
    Ok(MoveReply {
        ok: true,
        moved: input.credentials.into_keys().collect(),
    })
}

/// Unlike LAN restoration, disconnect uses the host's validated current origin,
/// including loopback on the isolated trial host.
pub(crate) fn revoke(
    root: &Path,
    origin: &str,
    credentials: &BTreeMap<String, String>,
) -> Result<(), ErrorCode> {
    if credentials.is_empty() {
        return Ok(());
    }
    update(
        root,
        origin,
        &named_credentials(credentials)?,
        Change::Revoke,
    )
}

// Match the controller's existing cancellation protocol on revoke and address move.
fn cancel_pending(base: &Path, owner: &str) -> Result<(), ErrorCode> {
    use std::{fs, io::ErrorKind};
    for dir in [base.to_owned(), base.join("speed")] {
        let bytes = match fs::read(dir.join("request.json")) {
            Ok(bytes) => bytes,
            Err(error) if error.kind() == ErrorKind::NotFound => continue,
            Err(_) => return Err(Unavailable),
        };
        let Ok(value) = serde_json::from_slice::<serde_json::Value>(&bytes) else {
            continue;
        };
        if value["owner"] == owner
            && let Some(id) = value["id"].as_str().filter(|id| valid_token(id))
        {
            let tmp = dir.join(format!(
                ".cancel-{:016x}",
                getrandom::u64().map_err(|_| Unavailable)?
            ));
            fs::write(&tmp, serde_json::json!({"id":id}).to_string()).map_err(|_| Unavailable)?;
            fs::rename(tmp, dir.join("cancel.json")).map_err(|_| Unavailable)?;
        }
    }
    Ok(())
}
