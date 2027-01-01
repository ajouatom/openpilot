use super::{RequestId, SettingsSource, invalid_json};
use axum::{Extension, Json, extract::rejection::JsonRejection, response::Response};
#[cfg(feature = "openapi")]
use carrot_protocol::ApiError;
#[cfg(any(unix, feature = "openapi"))]
use carrot_protocol::models::ModelSnapshot;
use carrot_protocol::models::{ModelRetry, ModelSelection};

pub(super) const MODELS: &str = "/api/v1/system/models";
pub(super) const MODEL_RETRY: &str = "/api/v1/system/models/retry";

#[cfg_attr(not(unix), allow(dead_code))]
enum Operation {
    Read,
    Select(ModelSelection),
    Retry(ModelRetry),
}

async fn run(id: RequestId, source: SettingsSource, op: Operation) -> Response {
    #[cfg(unix)]
    return super::settings::execute(id, move || snapshot(source, op)).await;
    #[cfg(not(unix))]
    {
        let _ = (source, op);
        super::failure(
            id,
            axum::http::StatusCode::SERVICE_UNAVAILABLE,
            carrot_protocol::ErrorCode::Unavailable,
        )
    }
}

#[cfg_attr(feature = "openapi", utoipa::path(get, path = MODELS, responses(
    (status = 200, description = "Boot selections, pending preferences and eGPU evidence", body = ModelSnapshot),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn get_models(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
) -> Response {
    run(id, source, Operation::Read).await
}

#[cfg_attr(feature = "openapi", utoipa::path(patch, path = MODELS, request_body = ModelSelection, responses(
    (status = 200, description = "Next boot selection verified on disk", body = ModelSnapshot),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn select_model(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
    body: Result<Json<ModelSelection>, JsonRejection>,
) -> Response {
    match body {
        Ok(Json(change)) => run(id, source, Operation::Select(change)).await,
        Err(error) => invalid_json(id, error),
    }
}

#[cfg_attr(feature = "openapi", utoipa::path(post, path = MODEL_RETRY, request_body = ModelRetry, responses(
    (status = 200, description = "Verification queued for the existing installer on a subsequent boot", body = ModelSnapshot),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn retry_model(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
    body: Result<Json<ModelRetry>, JsonRejection>,
) -> Response {
    match body {
        Ok(Json(change)) => run(id, source, Operation::Retry(change)).await,
        Err(error) => invalid_json(id, error),
    }
}

#[cfg(unix)]
fn snapshot(
    source: SettingsSource,
    op: Operation,
) -> Result<ModelSnapshot, carrot_protocol::ErrorCode> {
    use carrot_platform::models::{ModelError, egpu::Block};
    use carrot_protocol::{
        ErrorCode,
        models::{GpuRecovery, GpuStatus, ModelBlock, ModelKind},
    };

    let error = |e| match e {
        ModelError::Invalid => ErrorCode::InvalidRequest,
        ModelError::Conflict => ErrorCode::Conflict,
        ModelError::Read(_) => ErrorCode::Unavailable,
    };
    if source.recovers() {
        let files = source
            .recovery_models
            .as_ref()
            .ok_or(ErrorCode::Unavailable)?;
        let change = match &op {
            Operation::Read => None,
            Operation::Select(change) if matches!(change.kind, ModelKind::Internal) => {
                Some((change.id.as_str(), change.expected.as_str()))
            }
            _ => return Err(ErrorCode::Unavailable),
        };
        let (internal, internal_failed) = files.recovery_internal(change).map_err(error)?;
        // The recovery endpoint has no external choices or evidence of a running engine.
        return Ok(ModelSnapshot {
            internal: group(internal),
            internal_failed,
            external: carrot_protocol::models::ModelGroup {
                current: None,
                pending: String::new(),
                options: Vec::new(),
            },
            jetson_fresh: false,
            gpu: None,
            jetlink: None,
        });
    }
    let files = source.models.as_ref().ok_or(ErrorCode::Unavailable)?;
    if !matches!(op, Operation::Read) && !source.write_models {
        return Err(ErrorCode::Unavailable);
    }
    let library = match op {
        Operation::Select(change) => files
            .select(
                matches!(change.kind, ModelKind::Internal),
                &change.id,
                &change.expected,
            )
            .map_err(error)?,
        Operation::Read => files.library().map_err(|_| ErrorCode::Unavailable)?,
        Operation::Retry(change) => {
            if change.key.len() != 64 || !change.key.bytes().all(|b| b.is_ascii_hexdigit()) {
                return Err(ErrorCode::InvalidRequest);
            }
            files.request_retry(&change.key).map_err(error)?;
            files.library().map_err(|_| ErrorCode::Unavailable)?
        }
    };

    // A missing device signal is unknown. Boot selection alone cannot establish activity.
    let params = source.params().ok();
    let flag = |name| match params.as_ref()?.setting_int(name).ok()? {
        0 => Some(false),
        1 => Some(true),
        _ => None,
    };
    // modeld raises both flags before the first output is ready.
    let loading = flag("UsbGpuLoading");
    let active = match (flag("UsbGpuActive"), loading) {
        (Some(false), _) | (_, Some(true)) => Some(false),
        (Some(true), Some(false)) => Some(true),
        _ => None,
    };
    let failed = active != Some(true) && flag("UsbGpuStartupFailed") == Some(true);
    let gpu = files.egpu().ok().map(|status| GpuStatus {
        error: if failed {
            Some(status.runtime_error.unwrap_or("runtime"))
        } else {
            status.error
        }
        .map(str::to_owned),
        retry_seconds: status.retry_seconds,
        block: status.block.map(|block| match block {
            Block::Restart => ModelBlock::Restart,
            Block::Verify => ModelBlock::Verify,
            Block::Unknown => ModelBlock::Unknown,
        }),
        // A finished recovery can outlive its report by a moment.
        recovery: status
            .recovery
            .filter(|_| active != Some(true))
            .map(|recovery| GpuRecovery {
                state: recovery.state.into(),
                reason: recovery.reason.map(str::to_owned),
                attempts: recovery.attempts,
                limit: recovery.limit,
                retry_seconds: recovery.retry_seconds,
            }),
        seen: flag("UsbGpuHardwareSeen"),
        connected: flag("UsbGpuPresent"),
        active,
        loading,
        phase: status.phase,
        model: status.model,
        downloaded_bytes: status.downloaded_bytes,
        total_bytes: status.total_bytes,
        blocked: status.blocked,
        failure_phase: status.failure_phase,
        retry_pending: status.retry_pending,
        retry_key: status
            .retry_key
            .filter(|_| source.write_models && !status.retry_pending),
    });
    Ok(ModelSnapshot {
        external: group(library.external),
        internal: group(library.internal),
        internal_failed: library.internal_failed,
        jetson_fresh: library.jetson_fresh,
        gpu,
        jetlink: files.jetlink().map(jetlink),
    })
}

#[cfg(unix)]
fn jetlink(
    link: carrot_platform::models::jetlink::Jetlink,
) -> carrot_protocol::models::JetlinkStatus {
    use carrot_platform::models::jetlink::{Host, Severity};
    use carrot_protocol::models::{JetlinkHost, JetlinkSeverity, JetlinkStatus, JetlinkUpdate};
    let usb_block = link.detail.as_deref().and_then(usb_block);
    JetlinkStatus {
        host: match link.host {
            Host::Jetson => JetlinkHost::Jetson,
            Host::Mac => JetlinkHost::Mac,
            Host::Ios => JetlinkHost::Ios,
            Host::Android => JetlinkHost::Android,
            Host::Other => JetlinkHost::Other,
        },
        state: link.state.into(),
        severity: match link.severity {
            Severity::Ok => JetlinkSeverity::Ok,
            Severity::Warning => JetlinkSeverity::Warning,
            Severity::Error => JetlinkSeverity::Error,
            Severity::Unknown => JetlinkSeverity::Unknown,
        },
        stage: link.stage.map(str::to_owned),
        usb_block,
        detail: link
            .detail
            .map(|text| crate::diagnostics::masked(&text).trim().to_owned())
            .filter(|text| !text.is_empty()),
        update: link.update.map(|update| JetlinkUpdate {
            state: update.state,
            fraction: update.fraction,
        }),
        addresses: link.addresses,
        temperature: link.temperature,
        active: link.active,
        fresh: link.fresh,
    }
}

/// The USB helper prefixes its reason with `[adb-handoff:<code>]`.
#[cfg(unix)]
fn usb_block(text: &str) -> Option<String> {
    let (code, _) = text.split_once("[adb-handoff:")?.1.split_once(']')?;
    (!code.is_empty() && code.bytes().all(|b| b.is_ascii_lowercase() || b == b'_'))
        .then(|| code.to_owned())
}

#[cfg(unix)]
fn group(group: carrot_platform::models::Group) -> carrot_protocol::models::ModelGroup {
    use carrot_protocol::models::{ModelChoice, ModelGroup};
    ModelGroup {
        current: group.current,
        pending: group.pending,
        options: group
            .options
            .into_iter()
            .map(|item| ModelChoice {
                id: item.id,
                name: item.name,
                noo: item.noo,
                jetson_only: item.jetson_only,
                size: item.size,
                downloaded: item.downloaded,
                partial_bytes: item.partial_bytes,
                jetson_bytes: item.jetson_bytes,
            })
            .collect(),
    }
}
