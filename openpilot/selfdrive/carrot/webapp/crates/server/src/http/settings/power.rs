use super::*;
#[cfg(unix)]
use carrot_protocol::power::PowerAction;
use carrot_protocol::power::{PowerConfirmation, PowerRequest};
#[cfg(any(unix, feature = "openapi"))]
use carrot_protocol::power::{PowerPreview, PowerReceipt};

pub(in crate::http) const POWER_PREVIEW: &str = "/api/v1/system/power/preview";
pub(in crate::http) const POWER_APPLY: &str = "/api/v1/system/power/apply";

#[cfg(unix)]
impl SettingsSource {
    fn power_service(&self, action: PowerAction) -> Result<&crate::power::Power, ErrorCode> {
        let power = self.power.as_deref().ok_or(ErrorCode::Unavailable)?;
        // Retain the underlying writer grants even when a host enables power management.
        if (action == PowerAction::ResetSettings && self.writer(Writer::Settings).is_none())
            || (action == PowerAction::CompileRestart && !self.write_models)
        {
            return Err(ErrorCode::Unavailable);
        }
        Ok(power)
    }

    pub(in crate::http) fn preview_power(
        &self,
        action: PowerAction,
    ) -> Result<PowerPreview, ErrorCode> {
        if let Some(recovery) = &self.recovery {
            return recovery.preview(action);
        }
        self.power_service(action)?
            .preview(action, &self.params()?, self.models.as_deref())
    }

    pub(in crate::http) fn apply_power(
        &self,
        input: PowerConfirmation,
    ) -> Result<PowerReceipt, ErrorCode> {
        if let Some(recovery) = &self.recovery {
            return recovery.apply(&input);
        }
        self.power_service(input.action)?.apply(
            input,
            &self.params()?,
            self.models.as_deref(),
            |plan| {
                let root = self
                    .writer(Writer::Settings)
                    .ok_or(ErrorCode::Unavailable)?;
                let files = self.write_files(Writer::Settings)?;
                plan.apply(&root.dir, &root.prefix, &files, self.observer.as_deref())
            },
        )
    }
}

#[cfg_attr(feature = "openapi", utoipa::path(post, path = POWER_PREVIEW, request_body = PowerRequest, responses(
    (status = 200, description = "One-time confirmation for the current targets", body = PowerPreview),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(in crate::http) async fn preview_power(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
    input: Result<Json<PowerRequest>, JsonRejection>,
) -> Response {
    let input = match input {
        Ok(Json(data)) => data,
        Err(error) => return super::super::invalid_json(id, error),
    };
    #[cfg(unix)]
    return execute(id, move || source.preview_power(input.action)).await;
    #[cfg(not(unix))]
    unsupported(id, (source, input))
}

#[cfg_attr(feature = "openapi", utoipa::path(post, path = POWER_APPLY, request_body = PowerConfirmation, responses(
    (status = 200, description = "Confirmed writes, exclusions and power handoff status", body = PowerReceipt),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(in crate::http) async fn apply_power(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
    input: Result<Json<PowerConfirmation>, JsonRejection>,
) -> Response {
    let input = match input {
        Ok(Json(data)) => data,
        Err(error) => return super::super::invalid_json(id, error),
    };
    #[cfg(unix)]
    return execute(id, move || source.apply_power(input)).await;
    #[cfg(not(unix))]
    unsupported(id, (source, input))
}
