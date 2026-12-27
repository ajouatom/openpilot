use super::*;
#[cfg(unix)]
use crate::settings::edit;
#[cfg(unix)]
use carrot_protocol::settings::EditSource;
#[cfg(any(unix, feature = "openapi"))]
use carrot_protocol::settings::SavedSettingUnit;
use carrot_protocol::settings::{SettingUnitImport, SettingUnitPatch};

pub(in crate::http) const UNIT_IMPORT: &str = "/api/v1/settings/unit/import";
pub(in crate::http) const SETTING_UNIT: &str = "/api/v1/settings/unit";

#[cfg(unix)]
impl SettingsSource {
    pub(super) fn save(self, patch: SettingPatch) -> Result<SavedSetting, ErrorCode> {
        let source = match patch.source {
            None => "web_ui",
            Some(EditSource::Undo) => "undo",
            Some(EditSource::ResetDefaults) => "reset_defaults",
            Some(EditSource::Popular) => "popular",
        };
        self.save_from(patch, source)
    }

    #[cfg(target_os = "linux")]
    pub(in crate::http) fn save_assistant(
        &self,
        patch: SettingPatch,
    ) -> Result<SavedSetting, ErrorCode> {
        self.save_from(patch, "voice_assistant")
    }

    fn save_from(&self, patch: SettingPatch, source: &str) -> Result<SavedSetting, ErrorCode> {
        use carrot_protocol::{
            ErrorCode::{Conflict, InvalidRequest, Unavailable},
            settings::SettingValue,
        };
        let root = self.edit_root().ok_or(Unavailable)?;
        if !edit::valid_patch(&patch, root.writers.contains(&Writer::Settings)) {
            return Err(InvalidRequest);
        }
        // Same lock order as profile application. A history failure cannot
        // prevent or invalidate a verified Params write.
        let files = self.write_files(Writer::History).ok();
        let writer =
            carrot_platform::SettingsWriter::open(&root.dir, &root.prefix).map_err(write_error)?;
        let (mut data, scope) = settings::read(writer.params(), true).ok_or(Unavailable)?;
        let name = patch.name;
        let spec = &data.items.get(&name).ok_or(InvalidRequest)?.spec;
        if !settings::valid_setting(spec, &patch.value) {
            return Err(InvalidRequest);
        }
        if data.versions.get(&name) != Some(&patch.expected_version) {
            return Err(Conflict);
        }
        let history = files.as_ref().filter(|files| {
            scope.is_some() && self.observe(files, scope.as_deref(), &data, "device")
        });
        let raw = match &patch.value {
            SettingValue::Number(n) => n.to_string(),
            SettingValue::Text(text) => text.clone(),
        };
        writer.put_setting(&name, &raw).map_err(write_error)?;
        let (value, version) = edit::versioned(
            writer.params(),
            &name,
            spec,
            data.max_gap_levels,
            &edit::context(&data, scope.as_deref()),
        )
        .ok_or(Unavailable)?;
        if value != patch.value {
            return Err(Unavailable);
        }
        let previous = data.values.insert(name.clone(), value.clone());
        let history_failed = self.observer.is_some()
            && previous.as_ref() != Some(&value)
            && !history.is_some_and(|files| self.observe(files, scope.as_deref(), &data, source));
        Ok(SavedSetting {
            name,
            value,
            version,
            history_failed,
        })
    }

    fn import_units(self, mut incoming: SettingUnitImport) -> Result<SettingUnitImport, ErrorCode> {
        use carrot_protocol::ErrorCode::{InvalidRequest, Unavailable};
        let files = self.write_files(Writer::Settings)?;
        let (snapshot, _) = settings::read(&self.params()?, true).ok_or(Unavailable)?;
        let units = &mut incoming.units;
        if units.is_empty()
            || units.iter().any(|(name, &index)| {
                index == 0
                    || usize::from(index) >= StateFiles::UNIT_CYCLE.len()
                    || !edit::unit_enabled(&snapshot, name)
            })
        {
            return Err(InvalidRequest);
        }
        files.import_unit_indices(units).map_err(|_| Unavailable)?;
        Ok(incoming)
    }

    fn save_unit(self, patch: SettingUnitPatch) -> Result<SavedSettingUnit, ErrorCode> {
        use carrot_protocol::ErrorCode::{Conflict, InvalidRequest, Unavailable};
        let SettingUnitPatch {
            name,
            index,
            expected_index,
        } = patch;
        if usize::from(index.max(expected_index)) >= StateFiles::UNIT_CYCLE.len() {
            return Err(InvalidRequest);
        }
        self.writer(Writer::Settings).ok_or(Unavailable)?;
        if !edit::can_change_unit(&self.params()?, &name) {
            return Err(InvalidRequest);
        }
        let files = self.write_files(Writer::Settings)?;
        files
            .set_unit_index(&name, index, expected_index)
            .map_err(|error| match error {
                carrot_platform::ReadError::InvalidPatch => Conflict,
                _ => Unavailable,
            })?;
        if files
            .unit_indices()
            .map_err(|_| Unavailable)?
            .get(&name)
            .copied()
            .unwrap_or(0)
            != index
        {
            return Err(Unavailable);
        }
        Ok(SavedSettingUnit { name, index })
    }
}

#[cfg_attr(feature = "openapi", utoipa::path(patch, path = SETTING_UNIT,
    request_body = SettingUnitPatch, responses(
    (status = 200, description = "Re-read step multiplier index", body = SavedSettingUnit),
    (status = 409, description = "Step changed. Refresh the snapshot.", body = ApiError, content_type = "application/problem+json"),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(in crate::http) async fn update_setting_unit(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
    patch: Result<Json<SettingUnitPatch>, JsonRejection>,
) -> Response {
    let patch = match patch {
        Ok(Json(data)) => data,
        Err(error) => return crate::http::invalid_json(id, error),
    };
    #[cfg(unix)]
    return execute(id, move || source.save_unit(patch)).await;
    #[cfg(not(unix))]
    unsupported(id, (source, patch))
}

#[cfg_attr(feature = "openapi", utoipa::path(post, path = UNIT_IMPORT,
    request_body = SettingUnitImport, responses(
    (status = 200, description = "Current device indices for the requested keys", body = SettingUnitImport),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(in crate::http) async fn import_setting_units(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
    body: Result<Json<SettingUnitImport>, JsonRejection>,
) -> Response {
    let body = match body {
        Ok(Json(data)) => data,
        Err(error) => return crate::http::invalid_json(id, error),
    };
    #[cfg(unix)]
    return execute(id, move || source.import_units(body)).await;
    #[cfg(not(unix))]
    unsupported(id, (source, body))
}
