use super::*;
#[cfg(unix)]
use crate::settings::ssh::{Candidate, InvalidKeys, candidate, status};
use carrot_protocol::ssh::{SshKeyChange, SshKeyLookup};
#[cfg(feature = "openapi")]
use carrot_protocol::ssh::{SshKeyPreview, SshKeyStatus};

pub(in crate::http) const SSH_KEYS: &str = "/api/v1/ssh-keys";
pub(in crate::http) const SSH_PREVIEW: &str = "/api/v1/ssh-keys/preview";

#[cfg(unix)]
pub(super) type Lookup = Arc<dyn Fn(&str) -> Result<Vec<u8>, StatusCode> + Send + Sync>;

#[cfg(unix)]
impl SettingsRoot {
    /// This grant is independent of the stock developer toggles.
    pub fn with_ssh_keys(self) -> Self {
        let agent: ureq::Agent = https_config("CarrotPilot GitHub public keys")
            .build()
            .into();
        self.with_ssh_lookup(move |name| {
            let mut response = agent
                .get(format!("https://github.com/{name}.keys"))
                .call()
                .map_err(|error| {
                    if matches!(error, ureq::Error::Timeout(_)) {
                        StatusCode::GATEWAY_TIMEOUT
                    } else {
                        StatusCode::BAD_GATEWAY
                    }
                })?;
            match response.status() {
                StatusCode::OK => response
                    .body_mut()
                    .with_config()
                    .limit(Params::SSH_KEYS_LIMIT as u64)
                    .read_to_vec()
                    .map_err(|_| StatusCode::BAD_GATEWAY),
                code @ (StatusCode::NOT_FOUND
                | StatusCode::TOO_MANY_REQUESTS
                | StatusCode::FORBIDDEN) => Err(code),
                _ => Err(StatusCode::BAD_GATEWAY),
            }
        })
    }

    /// A host can provide an offline key source. No request can set a URL or file path.
    pub fn with_ssh_lookup(
        mut self,
        fetch: impl Fn(&str) -> Result<Vec<u8>, StatusCode> + Send + Sync + 'static,
    ) -> Self {
        self.ssh = Some(Arc::new(fetch));
        self
    }
}

#[cfg(unix)]
fn problem(id: RequestId, http: StatusCode) -> Response {
    let code = match http {
        StatusCode::BAD_REQUEST | StatusCode::UNPROCESSABLE_ENTITY => ErrorCode::InvalidRequest,
        StatusCode::NOT_FOUND => ErrorCode::NotFound,
        StatusCode::CONFLICT => ErrorCode::Conflict,
        StatusCode::FORBIDDEN => ErrorCode::Forbidden,
        _ => ErrorCode::Unavailable,
    };
    failure(id, http, code)
}

#[cfg(unix)]
async fn fetch(lookup: Lookup, username: String) -> Result<Candidate, StatusCode> {
    let username = username.trim().to_owned();
    if !Params::valid_github_username(&username) {
        return Err(StatusCode::BAD_REQUEST);
    }
    static REQUESTS: tokio::sync::Semaphore = tokio::sync::Semaphore::const_new(2);
    let permit = REQUESTS
        .try_acquire()
        .map_err(|_| StatusCode::TOO_MANY_REQUESTS)?;
    tokio::task::spawn_blocking(move || {
        let _permit = permit;
        let data = lookup(&username)?;
        candidate(username, &data).map_err(|error| match error {
            InvalidKeys::Empty => StatusCode::UNPROCESSABLE_ENTITY,
            InvalidKeys::Malformed => StatusCode::BAD_GATEWAY,
        })
    })
    .await
    .map_err(|_| StatusCode::SERVICE_UNAVAILABLE)?
}

#[cfg_attr(feature = "openapi", utoipa::path(get, path = SSH_KEYS, responses(
    (status = 200, description = "Account and public key fingerprints from this device", body = SshKeyStatus),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(in crate::http) async fn read_ssh_keys(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
) -> Response {
    #[cfg(unix)]
    return execute(id, move || {
        source
            .params()?
            .ssh_keys()
            .map(status)
            .map_err(|_| ErrorCode::Unavailable)
    })
    .await;
    #[cfg(not(unix))]
    unsupported(id, source)
}

#[cfg_attr(feature = "openapi", utoipa::path(post, path = SSH_PREVIEW, request_body = SshKeyLookup, responses(
    (status = 200, description = "Review the GitHub account and public key set without writing", body = SshKeyPreview),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(in crate::http) async fn preview_ssh_keys(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
    input: Result<Json<SshKeyLookup>, JsonRejection>,
) -> Response {
    let input = match input {
        Ok(Json(data)) => data,
        Err(error) => return super::super::invalid_json(id, error),
    };
    #[cfg(unix)]
    {
        let Some(lookup) = source.root.as_ref().and_then(|root| root.ssh.clone()) else {
            return request_error(id, ErrorCode::Unavailable);
        };
        match fetch(lookup, input.username).await {
            Ok(data) => Json(data.preview).into_response(),
            Err(error) => problem(id, error),
        }
    }
    #[cfg(not(unix))]
    unsupported(id, (source, input))
}

#[cfg_attr(feature = "openapi", utoipa::path(patch, path = SSH_KEYS, request_body = SshKeyChange, responses(
    (status = 200, description = "Key status after a confirmed import or removal", body = SshKeyStatus),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(in crate::http) async fn change_ssh_keys(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
    input: Result<Json<SshKeyChange>, JsonRejection>,
) -> Response {
    let input = match input {
        Ok(Json(data)) => data,
        Err(error) => return super::super::invalid_json(id, error),
    };
    #[cfg(unix)]
    {
        let Some(lookup) = source.root.as_ref().and_then(|root| root.ssh.clone()) else {
            return request_error(id, ErrorCode::Unavailable);
        };
        let (expected, next) = match input {
            SshKeyChange::Remove { expected } => (expected, None),
            SshKeyChange::Save {
                username,
                expected,
                digest,
            } => {
                if expected.is_empty() || digest.is_empty() {
                    return request_error(id, ErrorCode::InvalidRequest);
                }
                // No keys from the browser and no Params lock across network I/O.
                let next = match fetch(lookup, username).await {
                    Ok(data) if data.preview.digest == digest => data,
                    Ok(_) => return request_error(id, ErrorCode::Conflict),
                    Err(error) => return problem(id, error),
                };
                (expected, Some(next))
            }
        };
        execute(id, move || {
            if expected.is_empty() {
                return Err(ErrorCode::InvalidRequest);
            }
            let replacement = next
                .as_ref()
                .map(|keys| (keys.preview.username.as_str(), keys.records.as_str()));
            source
                .params()?
                .save_ssh_keys(&expected, replacement)
                .map(status)
                .map_err(write_error)
        })
        .await
    }
    #[cfg(not(unix))]
    unsupported(id, (source, input))
}
