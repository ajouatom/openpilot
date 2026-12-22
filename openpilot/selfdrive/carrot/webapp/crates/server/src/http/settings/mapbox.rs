use super::*;
#[cfg(unix)]
use carrot_protocol::mapbox::{MapboxCheck, MapboxKey};
#[cfg(any(unix, feature = "openapi"))]
use carrot_protocol::mapbox::{MapboxCheckResult, MapboxKeys, MapboxStatus};
use carrot_protocol::mapbox::{MapboxPatch, MapboxValidation};

#[cfg(unix)]
mod directions;
#[cfg(unix)]
mod search;
#[cfg(unix)]
pub(super) use search::search;

#[cfg(unix)]
mod transport {
    use std::time::Duration;
    use ureq::{
        Agent, Body, Error,
        config::ConfigBuilder,
        http::{Response, StatusCode},
        typestate::AgentScope,
    };

    pub(super) fn config(user_agent: &'static str) -> ConfigBuilder<AgentScope> {
        Agent::config_builder()
            .user_agent(user_agent)
            .https_only(true)
            .proxy(None)
            .max_redirects(0)
            .http_status_as_error(false)
            .timeout_connect(Some(Duration::from_secs(3)))
            .timeout_global(Some(Duration::from_secs(8)))
    }

    pub(super) enum Failure {
        Rejected,
        RateLimited,
        Offline,
        Unavailable,
    }

    // Never propagate the request URL, error details or upstream error body.
    impl From<Error> for Failure {
        fn from(error: Error) -> Self {
            match error {
                Error::ConnectionFailed
                | Error::HostNotFound
                | Error::Timeout(_)
                | Error::Io(_) => Self::Offline,
                _ => Self::Unavailable,
            }
        }
    }

    pub(super) fn body(
        response: Result<Response<Body>, Error>,
        limit: u64,
    ) -> Result<Vec<u8>, Failure> {
        let mut response = response?;
        match response.status() {
            StatusCode::UNAUTHORIZED | StatusCode::FORBIDDEN => return Err(Failure::Rejected),
            StatusCode::TOO_MANY_REQUESTS => return Err(Failure::RateLimited),
            StatusCode::OK => {}
            _ => return Err(Failure::Unavailable),
        }
        Ok(response
            .body_mut()
            .with_config()
            .limit(limit)
            .read_to_vec()?)
    }
}

pub(in crate::http) const MAPBOX_TOKENS: &str = "/api/v1/mapbox/tokens";
pub(in crate::http) const MAPBOX_VALIDATE: &str = "/api/v1/mapbox/validate";

#[cfg(unix)]
fn key(input: MapboxKey) -> carrot_platform::MapboxKey {
    match input {
        MapboxKey::Public => carrot_platform::MapboxKey::Public,
        MapboxKey::Secret => carrot_platform::MapboxKey::Secret,
    }
}

#[cfg(unix)]
fn status(stored: carrot_platform::MapboxStatus) -> MapboxStatus {
    MapboxStatus {
        configured: stored.configured,
        masked: stored.masked,
        revision: stored.revision,
    }
}

#[cfg_attr(feature = "openapi", utoipa::path(get, path = MAPBOX_TOKENS, responses(
    (status = 200, description = "Masked public and secret key status", body = MapboxKeys),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(in crate::http) async fn read_mapbox(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
) -> Response {
    #[cfg(unix)]
    return execute(id, move || {
        let params = source.params()?;
        let read = |kind| {
            params
                .mapbox_status(key(kind))
                .map(status)
                .map_err(|_| ErrorCode::Unavailable)
        };
        Ok(MapboxKeys {
            public: read(MapboxKey::Public)?,
            secret: read(MapboxKey::Secret)?,
        })
    })
    .await;
    #[cfg(not(unix))]
    unsupported(id, source)
}

#[cfg_attr(feature = "openapi", utoipa::path(patch, path = MAPBOX_TOKENS, request_body = MapboxPatch, responses(
    (status = 200, description = "Status of the changed key after read-back", body = MapboxStatus),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(in crate::http) async fn save_mapbox(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
    changes: Result<Json<MapboxPatch>, JsonRejection>,
) -> Response {
    let patch = match changes {
        Ok(Json(data)) => data,
        Err(error) => return super::super::invalid_json(id, error),
    };
    #[cfg(unix)]
    return execute(id, move || {
        source
            .writer(Writer::Mapbox)
            .ok_or(ErrorCode::Unavailable)?;
        let kind = key(patch.key);
        if patch.expected.is_empty() || patch.token.as_deref().is_some_and(|v| !kind.accepts(v)) {
            return Err(ErrorCode::InvalidRequest);
        }
        source
            .params()?
            .write_mapbox_token(kind, &patch.expected, patch.token.as_deref())
            .map(status)
            .map_err(write_error)
    })
    .await;
    #[cfg(not(unix))]
    unsupported(id, (source, patch))
}

#[cfg(unix)]
fn validate(
    source: SettingsSource,
    input: MapboxValidation,
) -> Result<MapboxCheckResult, ErrorCode> {
    source
        .writer(Writer::Mapbox)
        .ok_or(ErrorCode::Unavailable)?;
    let kind = key(input.key);
    let token = match input.token {
        Some(value) => Some(value),
        None => source
            .params()?
            .mapbox_token(kind)
            .map_err(|_| ErrorCode::Unavailable)?,
    };
    let result = match token.as_deref() {
        None | Some("") => MapboxCheck::Missing,
        Some(value) if !kind.accepts(value) => MapboxCheck::Invalid,
        Some(_) if matches!(input.key, MapboxKey::Secret) => MapboxCheck::FormatOnly,
        Some(public) => {
            // Keep the permit through blocking I/O even if the caller disconnects.
            static REQUESTS: tokio::sync::Semaphore = tokio::sync::Semaphore::const_new(2);
            match REQUESTS.try_acquire() {
                Ok(_permit) => directions::check(public),
                Err(_) => MapboxCheck::Unavailable,
            }
        }
    };
    Ok(MapboxCheckResult { result })
}

#[cfg_attr(feature = "openapi", utoipa::path(post, path = MAPBOX_VALIDATE, request_body = MapboxValidation, responses(
    (status = 200, description = "Directions check for a public key or local secret format check", body = MapboxCheckResult),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(in crate::http) async fn check_mapbox(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
    input: Result<Json<MapboxValidation>, JsonRejection>,
) -> Response {
    let input = match input {
        Ok(Json(data)) => data,
        Err(error) => return super::super::invalid_json(id, error),
    };
    #[cfg(unix)]
    return execute(id, move || validate(source, input)).await;
    #[cfg(not(unix))]
    unsupported(id, (source, input))
}
