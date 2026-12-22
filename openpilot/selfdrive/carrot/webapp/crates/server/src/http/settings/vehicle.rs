use super::*;
use carrot_protocol::vehicle::VehiclePatch;
#[cfg(any(unix, feature = "openapi"))]
use carrot_protocol::vehicle::VehicleSnapshot;

pub(in crate::http) const VEHICLE: &str = "/api/v1/device/vehicle";

#[cfg(unix)]
mod catalog {
    use super::*;
    use carrot_protocol::vehicle::VehicleOption;
    use std::collections::BTreeMap;

    pub(super) fn selection(
        source: SettingsSource,
        patch: Option<VehiclePatch>,
    ) -> Result<VehicleSnapshot, ErrorCode> {
        let models = settings::vehicle::models()?;
        let params = source.params()?;
        let selected = if let Some(patch) = patch {
            let root = source
                .writer(Writer::Vehicle)
                .ok_or(ErrorCode::Unavailable)?;
            if !models.contains_key(&patch.name) || patch.version.is_empty() {
                return Err(ErrorCode::InvalidRequest);
            }
            Params::select_vehicle(&root.dir, &root.prefix, &patch.version, &patch.name)
                .map_err(write_error)?
        } else {
            params
                .vehicle_selection()
                .map_err(|_| ErrorCode::Unavailable)?
        };
        let chosen = selected.selected.as_ref().and_then(|name| models.get(name));
        // Different model years can refer to the same platform. CarName is written only by card.
        let restart_required =
            chosen.map(|(_, platform)| selected.fingerprint.as_ref() != Some(platform));
        let mut options: BTreeMap<_, _> = models
            .iter()
            .map(|(name, (_, platform))| (name.clone(), Some(platform.clone())))
            .collect();
        for name in params.supported_cars() {
            options.entry(name).or_default();
        }
        Ok(VehicleSnapshot {
            selected: selected.selected,
            fingerprint: selected.fingerprint,
            restart_required,
            version: source
                .writer(Writer::Vehicle)
                .is_some()
                .then_some(selected.version),
            vehicles: options
                .into_iter()
                .map(|(name, platform)| VehicleOption { name, platform })
                .collect(),
        })
    }
}

#[cfg_attr(feature = "openapi", utoipa::path(get, path = VEHICLE, responses(
    (status = 200, description = "Manual selection, active fingerprint and vehicle catalog", body = VehicleSnapshot),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(in crate::http) async fn vehicle_selection(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
) -> Response {
    #[cfg(unix)]
    return execute(id, move || catalog::selection(source, None)).await;
    #[cfg(not(unix))]
    unsupported(id, source)
}

#[cfg_attr(feature = "openapi", utoipa::path(patch, path = VEHICLE, request_body = VehiclePatch, responses(
    (status = 200, description = "Saved vehicle and current fingerprint without restarting", body = VehicleSnapshot),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(in crate::http) async fn select_vehicle(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
    changes: Result<Json<VehiclePatch>, JsonRejection>,
) -> Response {
    let patch = match changes {
        Ok(Json(data)) => data,
        Err(error) => return super::super::invalid_json(id, error),
    };
    #[cfg(unix)]
    return execute(id, move || catalog::selection(source, Some(patch))).await;
    #[cfg(not(unix))]
    unsupported(id, (source, patch))
}
