use super::{RequestId, SettingsSource, failure, invalid_json};
use axum::{
    Extension, Json,
    extract::{FromRequest, FromRequestParts, Request},
    http::{StatusCode, header},
    response::{IntoResponse, Response},
};
#[cfg(feature = "openapi")]
use carrot_protocol::{
    ApiError,
    assistant::{AssistantReply, MoveReply, ProofReply},
};
use carrot_protocol::{
    ErrorCode,
    assistant::{AssistantRequest, MoveRequest, ProofRequest},
};

pub(super) const ASSISTANT: &str = "/api/v1/assistant/connection";
pub(super) const ASSISTANT_PROOF: &str = "/api/v1/assistant/connection/proof";
pub(super) const ASSISTANT_MOVE: &str = "/api/v1/assistant/connection/move";

/// All clients submit a JSON object. Reject positional arrays before Serde
/// can interpret them as structs. The original JSON preserves duplicate keys.
pub(super) struct ConnectionInput<T>(RequestId, String, T);

impl<S: Send + Sync, T: serde::de::DeserializeOwned + Send> FromRequest<S> for ConnectionInput<T> {
    type Rejection = Response;

    async fn from_request(req: Request, state: &S) -> Result<Self, Self::Rejection> {
        let (mut parts, body) = req.into_parts();
        let Extension(id) = Extension::<RequestId>::from_request_parts(&mut parts, state)
            .await
            .map_err(IntoResponse::into_response)?;
        // Access::guard has matched this single header against the bound listener.
        let Some(origin) = parts.headers.remove(header::ORIGIN) else {
            return Err(failure(id, StatusCode::FORBIDDEN, ErrorCode::Forbidden));
        };
        let origin = origin
            .to_str()
            .map_err(|_| failure(id, StatusCode::FORBIDDEN, ErrorCode::Forbidden))?;
        let Json(raw) = Json::<Box<serde_json::value::RawValue>>::from_request(
            Request::from_parts(parts, body),
            state,
        )
        .await
        .map_err(|error| match error.status() {
            StatusCode::UNSUPPORTED_MEDIA_TYPE => {
                failure(id, error.status(), ErrorCode::InvalidRequest)
            }
            _ => invalid_json(id, error),
        })?;
        if raw.get().starts_with('{')
            && let Ok(input) = serde_json::from_str(raw.get())
        {
            return Ok(Self(id, origin.to_owned(), input));
        }
        Err(failure(
            id,
            StatusCode::BAD_REQUEST,
            ErrorCode::InvalidRequest,
        ))
    }
}

#[cfg_attr(feature = "openapi", utoipa::path(post, path = ASSISTANT, request_body = AssistantRequest, responses(
    (status = 200, description = "Pair, inspect without consuming commands, or disconnect", body = AssistantReply),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn assistant_connection(
    Extension(source): Extension<SettingsSource>,
    ConnectionInput(id, origin, input): ConnectionInput<AssistantRequest>,
) -> Response {
    #[cfg(unix)]
    return super::settings::execute(id, move || {
        let relay = source.assistant.as_ref().ok_or(ErrorCode::Unavailable)?;
        let root = source.state_root.as_deref().ok_or(ErrorCode::Unavailable)?;
        crate::assistant::connect(relay, root, &origin, input)
    })
    .await;
    #[cfg(not(unix))]
    unsupported(id, (source, origin, input))
}

#[cfg_attr(feature = "openapi", utoipa::path(post, path = ASSISTANT_PROOF, request_body = ProofRequest, responses(
    (status = 200, description = "Proofs for matching existing local grants", body = ProofReply),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn assistant_proof(
    Extension(source): Extension<SettingsSource>,
    ConnectionInput(id, origin, input): ConnectionInput<ProofRequest>,
) -> Response {
    #[cfg(unix)]
    return super::settings::execute(id, move || {
        let root = source
            .assistant_grants
            .as_deref()
            .ok_or(ErrorCode::Unavailable)?;
        crate::assistant::grants::proof(root, &origin, input)
    })
    .await;
    #[cfg(not(unix))]
    unsupported(id, (source, origin, input))
}

#[cfg_attr(feature = "openapi", utoipa::path(post, path = ASSISTANT_MOVE, request_body = MoveRequest, responses(
    (status = 200, description = "Existing grants moved to the current origin", body = MoveReply),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn assistant_move(
    Extension(source): Extension<SettingsSource>,
    ConnectionInput(id, origin, input): ConnectionInput<MoveRequest>,
) -> Response {
    #[cfg(unix)]
    return super::settings::execute(id, move || {
        let root = source
            .assistant_grants
            .as_deref()
            .ok_or(ErrorCode::Unavailable)?;
        crate::assistant::grants::move_grants(root, &origin, input)
    })
    .await;
    #[cfg(not(unix))]
    unsupported(id, (source, origin, input))
}

#[cfg(not(unix))]
fn unsupported(id: RequestId, _: impl Sized) -> Response {
    failure(id, StatusCode::SERVICE_UNAVAILABLE, ErrorCode::Unavailable)
}
