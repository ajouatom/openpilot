use super::*;
use crate::http::ApiPath;
#[cfg(feature = "openapi")]
use carrot_protocol::stock::StockNetwork;
use carrot_protocol::stock::StockPatch;
#[cfg(any(unix, feature = "openapi"))]
use carrot_protocol::stock::{StockControl, StockSnapshot};

pub(in crate::http) const STOCK: &str = "/api/v1/device/settings";
pub(in crate::http) const STOCK_NETWORK: &str = "/api/v1/device/network";
pub(in crate::http) const GUIDE_PAGE: &str = "/api/v1/device/guide/{page}";

#[cfg(unix)]
fn control(item: carrot_platform::StockControl, editable: bool) -> StockControl {
    let writable = editable && item.writable;
    StockControl {
        key: item.key.to_owned(),
        value: item.value,
        version: if writable { item.version } else { None },
        writable,
        confirm: item.confirm,
    }
}

#[cfg_attr(feature = "openapi", utoipa::path(get, path = STOCK, responses(
    (status = 200, description = "Stock device settings, separate from Carrot profiles", body = StockSnapshot),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(in crate::http) async fn get_stock_settings(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
) -> Response {
    #[cfg(unix)]
    return execute(id, move || {
        let params = source.params()?;
        let editable = source.writer(Writer::Stock).is_some();
        let mut identity = params.stock_identity();
        let hardware = source
            .root
            .as_ref()
            .and_then(|root| root.device_identity_root.as_deref())
            .map(carrot_platform::SystemFiles::device_type_at)
            .or_else(|| {
                source
                    .system
                    .as_ref()
                    .map(crate::system::SystemSource::device_type)
            });
        if let Some(result) = hardware {
            // A stale Param must not select another product's regulatory document.
            identity.remove("DeviceType");
            if let Ok(model) = result {
                identity.insert("DeviceType".into(), model);
            }
        }
        let calibration = params
            .calibration_message()
            .ok()
            .and_then(|data| cereal_bridge::parse_calibration(&data))
            .map(|c| carrot_protocol::stock::Calibration {
                status: c.status.into(),
                pitch: c.pitch,
                yaw: c.yaw,
            });
        Ok(StockSnapshot {
            identity,
            software: params.stock_software(),
            controls: params
                .stock_controls()
                .into_iter()
                .map(|item| control(item, editable))
                .collect(),
            calibration,
            guide_pages: source.guide.as_ref().map_or(0, |guide| guide.pages),
        })
    })
    .await;
    #[cfg(not(unix))]
    unsupported(id, source)
}

#[cfg_attr(feature = "openapi", utoipa::path(patch, path = STOCK, request_body = StockPatch, responses(
    (status = 200, description = "Verified value of one stock control", body = StockControl),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(in crate::http) async fn update_stock_setting(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
    changes: Result<Json<StockPatch>, JsonRejection>,
) -> Response {
    let patch = match changes {
        Ok(Json(data)) => data,
        Err(error) => return super::super::invalid_json(id, error),
    };
    #[cfg(unix)]
    return execute(id, move || {
        let root = source.writer(Writer::Stock).ok_or(ErrorCode::Unavailable)?;
        if patch.version.is_empty() {
            return Err(ErrorCode::InvalidRequest);
        }
        let saved = Params::update_stock(
            &root.dir,
            &root.prefix,
            &patch.key,
            &patch.version,
            &patch.value,
            patch.confirmed,
        )
        .map_err(write_error)?;
        Ok(control(saved, true))
    })
    .await;
    #[cfg(not(unix))]
    unsupported(id, (source, patch))
}

#[cfg_attr(feature = "openapi", utoipa::path(get, path = STOCK_NETWORK, responses(
    (status = 200, description = "Read-only station cache", body = StockNetwork),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(in crate::http) async fn get_stock_network(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
) -> Response {
    network(id, source, false).await
}

#[cfg_attr(feature = "openapi", utoipa::path(post, path = STOCK_NETWORK, responses(
    (status = 200, description = "Station list after a requested scan", body = StockNetwork),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(in crate::http) async fn refresh_stock_network(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
) -> Response {
    network(id, source, true).await
}

async fn network(id: RequestId, source: SettingsSource, rescan: bool) -> Response {
    #[cfg(unix)]
    return execute(id, move || {
        let params = source.params().ok();
        let service = source.network.ok_or(ErrorCode::Unavailable)?;
        let mut data = if rescan {
            service.rescan()
        } else {
            service.read()
        }
        .ok_or(ErrorCode::Unavailable)?;
        data.sim_state = source.system.and_then(|system| system.sim_state());
        if let Some(params) = params {
            data.hotspot = params.stock_hotspot();
            data.roaming = params.stock_roaming();
            data.metered = params.stock_metered();
            data.apn = params.stock_apn();
        }
        Ok(data)
    })
    .await;
    #[cfg(not(unix))]
    unsupported(id, (source, rescan))
}

#[cfg_attr(feature = "openapi", utoipa::path(get, path = GUIDE_PAGE,
    params(("page" = u8, Path, description = "One-based guide page")), responses(
    (status = 200, description = "Original training page", body = inline(Png), content_type = "image/png"),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(in crate::http) async fn get_guide_page(
    ApiPath(id, page): ApiPath,
    Extension(source): Extension<SettingsSource>,
) -> Response {
    #[cfg(unix)]
    {
        let Some(guide) = source.guide else {
            return request_error(id, ErrorCode::Unavailable);
        };
        let Ok(number) = page.parse::<u8>() else {
            return request_error(id, ErrorCode::NotFound);
        };
        if !(1..=guide.pages).contains(&number) {
            return request_error(id, ErrorCode::NotFound);
        }
        // Dropping the HTTP future closes the receiver. A blocking read only
        // observes cancellation between chunks, not by aborting its JoinHandle.
        let (tx, rx) = tokio::sync::oneshot::channel();
        tokio::task::spawn_blocking(move || {
            let result = guide.page(number, || !tx.is_closed());
            let _ = tx.send(result);
        });
        match rx.await {
            Ok(Ok(bytes)) => Png(bytes).into_response(),
            _ => request_error(id, ErrorCode::Unavailable),
        }
    }
    #[cfg(not(unix))]
    unsupported(id, (source, page))
}
