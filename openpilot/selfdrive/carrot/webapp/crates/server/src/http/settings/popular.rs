use super::*;
#[cfg(feature = "openapi")]
use carrot_protocol::popular::PopularValues;

pub(in crate::http) const POPULAR: &str = "/api/v1/settings/popular";
pub(in crate::http) const POPULAR_REFRESH: &str = "/api/v1/settings/popular/refresh";

#[cfg_attr(feature = "openapi", utoipa::path(get, path = POPULAR, responses(
    (status = 200, description = "Vehicle setting distributions, download only", body = PopularValues),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(in crate::http) async fn setting_popular_values(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
) -> Response {
    load(id, source, false).await
}

#[cfg_attr(feature = "openapi", utoipa::path(post, path = POPULAR_REFRESH, responses(
    (status = 200, description = "Manual refresh and separate collection result", body = PopularValues),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(in crate::http) async fn refresh_setting_popular_values(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
) -> Response {
    load(id, source, true).await
}

async fn load(id: RequestId, source: SettingsSource, manual: bool) -> Response {
    #[cfg(unix)]
    {
        let Some(service) = source.popular.clone() else {
            return request_error(id, ErrorCode::Unavailable);
        };
        // Wait outside the blocking pool. Overlapping refreshes share one request.
        let requested = std::time::Instant::now();
        let mut service = service.lock_owned().await;
        execute(id, move || {
            service.load(&source.params()?, manual, requested, || {
                source.access.parked()
            })
        })
        .await
    }
    #[cfg(not(unix))]
    unsupported(id, (source, manual))
}
