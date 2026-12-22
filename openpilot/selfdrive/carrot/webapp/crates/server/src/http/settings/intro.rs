use super::*;
use carrot_protocol::intro::IntroRequest;
#[cfg(feature = "openapi")]
use carrot_protocol::{ApplyResult, intro::IntroState};

pub(in crate::http) const INTRO_STATE: &str = "/api/v1/intro/state";
pub(in crate::http) const INTRO_COMPLETE: &str = "/api/v1/intro/complete";

#[cfg_attr(feature = "openapi", utoipa::path(get, path = INTRO_STATE, responses(
    (status = 200, description = "Read setup eligibility without changing the device", body = IntroState),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(in crate::http) async fn intro_state(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
) -> Response {
    #[cfg(unix)]
    return execute(id, move || {
        settings::intro::state(&source.read_files()?, &source.params()?)
    })
    .await;
    #[cfg(not(unix))]
    unsupported(id, source)
}

#[cfg_attr(feature = "openapi", utoipa::path(post, path = INTRO_COMPLETE, request_body = IntroRequest, responses(
    (status = 200, description = "Verified device setup and recorded completion", body = ApplyResult),
    (status = 500, description = "Incomplete setup. Read state before retrying.", body = ApiError, content_type = "application/problem+json"),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(in crate::http) async fn complete_intro(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
    body: Result<Json<IntroRequest>, JsonRejection>,
) -> Response {
    let request = match body {
        Ok(Json(request)) => request,
        Err(error) => return crate::http::invalid_json(id, error),
    };
    #[cfg(unix)]
    return source
        .apply_batch(id, Writer::Intro, move |files, root, observer| {
            settings::intro::complete(files, &root.dir, &root.prefix, request, observer)
        })
        .await;
    #[cfg(not(unix))]
    unsupported(id, (source, request))
}
