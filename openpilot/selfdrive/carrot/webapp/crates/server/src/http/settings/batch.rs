//! Profile application and backup restore share lock ordering and result handling.
use super::*;
#[cfg(unix)]
use crate::settings::backup;
#[cfg(unix)]
use carrot_platform::SettingsWriter;
#[cfg(any(unix, feature = "openapi"))]
use carrot_protocol::ApplyResult;
use carrot_protocol::backup::BackupRestore;
#[cfg(feature = "openapi")]
use carrot_protocol::backup::PreviousBackup;

pub(in crate::http) const BACKUP_PREVIOUS: &str = "/api/v1/system/backup/previous";
pub(in crate::http) const BACKUP_RESTORE: &str = "/api/v1/system/backup/restore";

#[cfg(unix)]
impl SettingsSource {
    pub(in crate::http) fn compare_backup(
        &self,
        payload: &str,
    ) -> Result<carrot_protocol::backup::BackupPreview, ErrorCode> {
        let params = self.params()?;
        if self.writer(Writer::Restore).is_none() {
            return backup::preview(&params, payload);
        }
        backup::restore::preview(&self.read_files()?, &params, payload)
    }

    pub(super) async fn apply_batch(
        self,
        id: RequestId,
        grant: Writer,
        apply: impl FnOnce(
            &StateFiles,
            &SettingsWriter,
            Option<&settings::audit::Observer>,
        ) -> Result<ApplyResult, ErrorCode>
        + Send
        + 'static,
    ) -> Response {
        let outcome = tokio::task::spawn_blocking(move || {
            let root = self.writer(grant).ok_or(ErrorCode::Unavailable)?;
            // State first, then Params. Same ordering as a single setting write.
            let files = self.write_files(grant)?;
            let writer = SettingsWriter::open(&root.dir, &root.prefix)
                .map_err(|_| ErrorCode::Unavailable)?;
            apply(&files, &writer, self.observer.as_deref())
        })
        .await
        .unwrap_or(Err(ErrorCode::Unavailable));
        match outcome {
            Ok(result) if result.failed.is_empty() && !result.incomplete => {
                Json(result).into_response()
            }
            Ok(result) => crate::http::problem_response(
                id,
                StatusCode::INTERNAL_SERVER_ERROR,
                ErrorCode::PartialFailure,
                Some(result),
            ),
            Err(code) => request_error(id, code),
        }
    }
}

#[cfg_attr(feature = "openapi", utoipa::path(get, path = BACKUP_PREVIOUS, responses(
    (status = 200, description = "Values saved before the last restore, empty if none", body = PreviousBackup),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(in crate::http) async fn previous_backup(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
) -> Response {
    #[cfg(unix)]
    return execute(id, move || {
        source
            .writer(Writer::Restore)
            .ok_or(ErrorCode::Unavailable)?;
        backup::restore::previous(&source.read_files()?)
    })
    .await;
    #[cfg(not(unix))]
    unsupported(id, source)
}

#[cfg_attr(feature = "openapi", utoipa::path(post, path = BACKUP_RESTORE, request_body = BackupRestore, responses(
    (status = 200, description = "Selected settings restored and read back", body = ApplyResult),
    (status = 500, description = "Partial or unconfirmed writes. Compare again.", body = ApiError, content_type = "application/problem+json"),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(in crate::http) async fn restore_backup(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
    body: Result<Json<BackupRestore>, JsonRejection>,
) -> Response {
    let patch = match body {
        Ok(Json(data)) => data,
        Err(error) => return crate::http::invalid_json(id, error),
    };
    #[cfg(unix)]
    return source
        .apply_batch(id, Writer::Restore, move |files, writer, observer| {
            backup::restore::apply(files, writer, patch, observer)
        })
        .await;
    #[cfg(not(unix))]
    unsupported(id, (source, patch))
}
