mod access;
mod job_routes;
mod preferences;
mod static_files;
use crate::jobs::JobStore;
pub use access::{Access, Credentials, Policy, VehicleState};
use job_routes::*;
use preferences::*;
use std::sync::atomic::{AtomicU64, Ordering};

use axum::{
    Extension, Json, Router,
    extract::{DefaultBodyLimit, Request},
    http::{HeaderValue, StatusCode, header},
    middleware::{self, Next},
    response::{IntoResponse, Response},
    routing::{delete, get, patch, post},
};
use carrot_protocol::{ApiError, Capabilities, ErrorCode, Health, PROTOCOL_VERSION, SessionInfo};

const BUILD_ID: &str = match option_env!("CARROT_WEB_BUILD_ID") {
    Some(id) => id,
    None => "local",
};
const HEALTH: &str = "/api/v1/health";
const CAPABILITIES: &str = "/api/v1/capabilities";
const SESSION: &str = "/api/v1/session";

/// Process liveness only. This does not indicate device readiness.
#[cfg_attr(feature = "openapi", utoipa::path(get, path = HEALTH, responses(
    (status = 200, description = "Running build", body = Health),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
async fn health() -> Json<Health> {
    Json(Health {
        server_build_id: BUILD_ID.into(),
    })
}

/// Version and available operations. Clients must ignore unknown features.
#[cfg_attr(feature = "openapi", utoipa::path(get, path = CAPABILITIES, responses(
    (status = 200, description = "Server capabilities", body = Capabilities),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
async fn capabilities(Extension(root): Extension<PreferencesRoot>) -> Json<Capabilities> {
    Json(Capabilities {
        protocol_version: PROTOCOL_VERSION,
        server_build_id: BUILD_ID.into(),
        supported_features: OPERATIONS
            .iter()
            .filter(|(path, _)| *path != WEB_SETTINGS || root.available())
            .map(|(_, name)| (*name).to_owned())
            .collect(),
    })
}

/// Inspect the current session without returning its credentials.
#[cfg_attr(feature = "openapi", utoipa::path(get, path = SESSION, security(("bearer" = [])), responses(
    (status = 200, description = "Current session", body = SessionInfo),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
async fn session(Extension(info): Extension<SessionInfo>) -> Json<SessionInfo> {
    Json(info)
}

/// Revoke only the calling session. Requires the exact browser origin.
#[cfg_attr(feature = "openapi", utoipa::path(delete, path = SESSION,
    security(("bearer" = [], "csrf" = [])), responses(
    (status = 204, description = "Session revoked"),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
async fn sign_out() -> StatusCode {
    StatusCode::NO_CONTENT
}

#[derive(Clone, Copy)]
struct RequestId(u64);

async fn response_headers(mut request: Request, next: Next) -> Response {
    static SEQUENCE: AtomicU64 = AtomicU64::new(1);
    let id = RequestId(SEQUENCE.fetch_add(1, Ordering::Relaxed));
    request.extensions_mut().insert(id);
    let mut response = next.run(request).await;
    response
        .headers_mut()
        .entry(header::CACHE_CONTROL)
        .or_insert(HeaderValue::from_static("no-store"));
    response.headers_mut().insert("x-request-id", id.0.into());
    response
}

fn failure(id: RequestId, status: StatusCode, code: ErrorCode) -> Response {
    let problem = ApiError {
        problem_type: "about:blank".into(),
        title: status.canonical_reason().unwrap_or("Unknown status").into(),
        status: status.as_u16(),
        detail: None,
        code,
        request_id: id.0.to_string(),
        result: None,
    };
    (
        status,
        [(header::CONTENT_TYPE, "application/problem+json")],
        Json(problem),
    )
        .into_response()
}

async fn not_found(Extension(id): Extension<RequestId>) -> Response {
    failure(id, StatusCode::NOT_FOUND, ErrorCode::NotFound)
}

async fn method_not_allowed(Extension(id): Extension<RequestId>) -> Response {
    failure(
        id,
        StatusCode::METHOD_NOT_ALLOWED,
        ErrorCode::MethodNotAllowed,
    )
}

// Keep discovery, routing and the build-only OpenAPI exporter in lockstep.
macro_rules! routes {
    ($($method:ident $path:ident => $handler:ident : $policy:ident),+ $(,)?) => {
        const OPERATIONS: &[(&str, &str)] = &[$(($path, stringify!($handler))),+];

        #[cfg(feature = "openapi")]
        #[derive(utoipa::OpenApi)]
        #[openapi(info(title = "Carrot Web"), paths($($handler),+))]
        pub struct ApiDoc;

        fn api(access: Access) -> Router {
            Router::new()$(.route($path, access.guard(Policy::$policy, $method($handler))))+
        }
    };
}

routes!(
    get HEALTH => health: Public,
    get CAPABILITIES => capabilities: Public,
    get SESSION => session: Read,
    delete SESSION => sign_out: Revoke,
    get WEB_SETTINGS => read_preferences: Read,
    patch WEB_SETTINGS => update_preferences: Maintenance,
    get JOBS => list_jobs: Read,
    get JOB => get_job: Read,
    post CANCEL_JOB => cancel_job: Maintenance,
    delete FINISHED_JOBS => clear_finished_jobs: Maintenance,
);

pub fn router(access: Access) -> Router {
    router_with_jobs(access, JobStore::memory())
}

pub fn router_with_jobs(access: Access, jobs: JobStore) -> Router {
    router_with_services(access, jobs, None)
}

/// Only a trusted host can supply a settings root. Standalone preflight is read-isolated.
pub fn router_with_services(
    access: Access,
    jobs: JobStore,
    data_root: Option<std::path::PathBuf>,
) -> Router {
    api(access.clone())
        .layer(DefaultBodyLimit::max(4096))
        .merge(static_files::routes(&access))
        .layer(Extension(PreferencesRoot(data_root)))
        .layer(Extension(jobs))
        .method_not_allowed_fallback(method_not_allowed)
        .fallback(not_found)
        .layer(middleware::from_fn(response_headers))
}
