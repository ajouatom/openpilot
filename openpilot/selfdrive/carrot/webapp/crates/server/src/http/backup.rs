use super::{RequestId, SettingsSource, invalid_json};
#[cfg(unix)]
use crate::settings::backup;
use axum::{Extension, Json, extract::rejection::JsonRejection, response::Response};
use carrot_protocol::backup::BackupInput;
#[cfg(feature = "openapi")]
use carrot_protocol::{
    ApiError,
    backup::{BackupPreview, BackupQr},
};

pub(super) const BACKUP: &str = "/api/v1/system/backup";
pub(super) const BACKUP_QR: &str = "/api/v1/system/backup/qr";
pub(super) const BACKUP_PREVIEW: &str = "/api/v1/system/backup/preview";
pub(super) const ANDROID_BACKUP: &str = "/download/params_backup.json";

#[cfg(not(unix))]
fn unavailable(id: RequestId, _: SettingsSource) -> Response {
    super::failure(
        id,
        axum::http::StatusCode::SERVICE_UNAVAILABLE,
        carrot_protocol::ErrorCode::Unavailable,
    )
}

#[cfg_attr(feature = "openapi", utoipa::path(get, path = BACKUP, responses(
    (status = 200, description = "Current settings as a JSON attachment", body = std::collections::BTreeMap<String, String>),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn download_backup(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
) -> Response {
    #[cfg(unix)]
    {
        use axum::http::{HeaderValue, header::CONTENT_DISPOSITION};
        let mut response =
            super::settings::execute(id, move || backup::export(&source.params()?)).await;
        if response.status().is_success() {
            response.headers_mut().insert(
                CONTENT_DISPOSITION,
                HeaderValue::from_static("attachment; filename=params_backup.json"),
            );
        }
        response
    }
    #[cfg(not(unix))]
    unavailable(id, source)
}

#[cfg_attr(feature = "openapi", utoipa::path(get, path = BACKUP_QR, responses(
    (status = 200, description = "CQR4 backup for offline QR rendering", body = BackupQr),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn get_backup_qr(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
) -> Response {
    #[cfg(unix)]
    return super::settings::execute(id, move || backup::qr(&source.params()?)).await;
    #[cfg(not(unix))]
    unavailable(id, source)
}

#[cfg_attr(feature = "openapi", utoipa::path(post, path = BACKUP_PREVIEW, request_body = BackupInput, responses(
    (status = 200, description = "Compare a JSON or QR backup without writing any values", body = BackupPreview),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn preview_backup(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
    body: Result<Json<BackupInput>, JsonRejection>,
) -> Response {
    let input = match body {
        Ok(Json(input)) => input,
        Err(error) => return invalid_json(id, error),
    };
    #[cfg(unix)]
    return super::settings::execute(id, move || {
        backup::preview(&source.params()?, &input.payload)
    })
    .await;
    #[cfg(not(unix))]
    {
        let _ = input;
        unavailable(id, source)
    }
}
