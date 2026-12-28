//! Account connection and address migration are independent of command execution.
#[cfg(target_os = "linux")]
pub(crate) mod device;
#[cfg(target_os = "linux")]
pub(crate) mod execution;
pub(crate) mod grants;
#[cfg(target_os = "linux")]
pub(crate) mod permissions;
mod relay;
#[cfg(target_os = "linux")]
pub(crate) mod setting;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub(crate) enum Role {
    Settings,
    Tools,
    Drive,
}
pub use relay::AssistantRelay;

use carrot_protocol::ErrorCode;
use carrot_protocol::assistant::AssistantRequest;
use std::path::Path;

fn valid_token(value: &str) -> bool {
    value.len() == 43
        && value
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || matches!(b, b'_' | b'-'))
}

pub(crate) fn before_connect(
    root: &Path,
    origin: &str,
    input: &AssistantRequest,
) -> Result<(), ErrorCode> {
    if let AssistantRequest::Disconnect {
        browser_token,
        credentials,
    } = input
    {
        if !valid_token(browser_token) {
            return Err(ErrorCode::InvalidRequest);
        }
        // Match the existing client: revoke locally first. A retry tolerates already removed grants.
        grants::revoke(root, origin, credentials)?;
    }
    Ok(())
}
