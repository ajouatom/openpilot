use super::*;
#[cfg(any(unix, feature = "openapi"))]
use carrot_protocol::drive::RecordingReceipt;
use carrot_protocol::drive::RecordingRequest;

pub(in crate::http) const RECORDING: &str = "/api/v1/drive/recording";

#[cfg(unix)]
impl SettingsSource {
    pub(in crate::http) fn request_recording(
        &self,
        enabled: bool,
    ) -> Result<RecordingReceipt, ErrorCode> {
        self.writer(Writer::Recording)
            .ok_or(ErrorCode::Unavailable)?;
        self.params()?
            .request_recording(enabled)
            .map_err(write_error)?;
        Ok(RecordingReceipt { requested: enabled })
    }
}

#[cfg_attr(feature = "openapi", utoipa::path(patch, path = RECORDING, request_body = RecordingRequest, responses(
    (status = 200, description = "Requested value saved. Wait for uiDebug to confirm recording.", body = RecordingReceipt),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(in crate::http) async fn request_recording(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
    input: Result<Json<RecordingRequest>, JsonRejection>,
) -> Response {
    let enabled = match input {
        Ok(Json(input)) => input.enabled,
        Err(error) => return super::super::invalid_json(id, error),
    };
    #[cfg(unix)]
    return execute(id, move || source.request_recording(enabled)).await;
    #[cfg(not(unix))]
    unsupported(id, (source, enabled))
}
