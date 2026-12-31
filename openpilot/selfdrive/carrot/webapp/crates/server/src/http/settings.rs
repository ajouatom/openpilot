mod batch;
pub(super) use batch::*;
mod destination;
pub(super) use destination::*;
mod edit;
pub(super) use edit::*;
mod intro;
pub(super) use intro::*;
mod mapbox;
pub(super) use mapbox::*;
mod popular;
pub(super) use popular::*;
mod power;
pub(super) use power::*;
mod profiles;
pub(super) use profiles::*;
mod recording;
pub(super) use recording::*;
mod sound;
pub(super) use sound::*;
mod ssh;
pub(super) use ssh::*;
mod stock;
mod vehicle;
pub(super) use stock::*;
pub(super) use vehicle::*;

use super::{RequestId, access::LocalPeer, failure, static_files::encoding};
use crate::settings;
use axum::{
    Extension, Json,
    extract::rejection::JsonRejection,
    http::{HeaderMap, HeaderValue, StatusCode, header},
    response::{IntoResponse, Response},
};
#[cfg(unix)]
use carrot_platform::{Params, StateFiles};
#[cfg(feature = "openapi")]
use carrot_protocol::ApiError;
#[cfg(any(unix, feature = "openapi"))]
use carrot_protocol::settings::{SavedSetting, SettingFavorites, SettingsAudit, SettingsHistory};
use carrot_protocol::{
    ErrorCode,
    settings::{FavoritePatch, SaveBaseline, SettingPatch, SettingsSnapshot},
};
use flate2::{Compression, write::GzEncoder};
use std::{collections::BTreeSet, io::Write, path::PathBuf, sync::Arc};

pub(super) const SETTINGS_AUDIT: &str = "/api/v1/settings/audit";
pub(super) const SETTINGS_HISTORY: &str = "/api/v1/settings/history";
pub(super) const SETTINGS_BASELINE: &str = "/api/v1/settings/baseline";
pub(super) const SETTINGS_FAVORITES: &str = "/api/v1/settings/favorites";
pub(super) const SETTINGS: &str = "/api/v1/settings/snapshot";
pub(super) const SETTING_VALUE: &str = "/api/v1/settings/value";

#[derive(Clone, Copy, Eq, Ord, PartialEq, PartialOrd)]
enum Writer {
    Brightness,
    Settings,
    Profiles,
    Restore,
    Intro,
    Stock,
    Vehicle,
    Mapbox,
    Destination,
    Recording,
    History,
}

/// Each trial writer requires an explicit grant from the host.
#[derive(Clone)]
#[must_use]
pub struct SettingsRoot {
    dir: PathBuf,
    prefix: String,
    writers: BTreeSet<Writer>,
    navigation: Option<PathBuf>,
    sound: Option<(PathBuf, bool)>,
    #[cfg(unix)]
    device_identity_root: Option<PathBuf>,
    #[cfg(unix)]
    ssh: Option<ssh::Lookup>,
}

impl SettingsRoot {
    pub fn read_only(dir: PathBuf, prefix: String) -> Self {
        Self {
            dir,
            prefix,
            writers: BTreeSet::new(),
            navigation: None,
            sound: None,
            #[cfg(unix)]
            device_identity_root: None,
            #[cfg(unix)]
            ssh: None,
        }
    }

    /// Read only the device-tree model for stock settings, without enabling system diagnostics.
    #[cfg(unix)]
    pub fn with_device_identity(mut self, root: PathBuf) -> Self {
        self.device_identity_root = Some(root);
        self
    }

    /// The host selects the asset tree and hardware variant at startup.
    pub fn with_sound(mut self, assets: PathBuf, tizi: bool) -> Self {
        self.sound = Some((assets, tizi));
        self
    }

    pub fn with_recording(mut self) -> Self {
        self.writers.insert(Writer::Recording);
        self
    }

    /// Attach the map producer's shared directory and its temporary Params.
    /// A read-only host must not request rendering or issue external searches.
    pub fn with_navigation(mut self, shared: PathBuf, writable: bool) -> Self {
        self.navigation = Some(shared);
        if writable {
            self.writers.insert(Writer::Destination);
        } else {
            self.writers.remove(&Writer::Destination);
        }
        self
    }

    /// Allow changes to navigation credentials and explicit Directions checks.
    pub fn with_mapbox(mut self) -> Self {
        self.writers.insert(Writer::Mapbox);
        self
    }

    pub fn with_brightness(mut self) -> Self {
        self.writers.insert(Writer::Brightness);
        self
    }

    /// Allow direct edits from the current catalog and per-setting step preferences.
    pub fn with_settings(mut self) -> Self {
        self.writers.insert(Writer::Settings);
        self
    }

    /// Save profiles and apply selected profile values to Params.
    pub fn with_profiles(mut self) -> Self {
        self.writers.insert(Writer::Profiles);
        self
    }

    /// Allow selected restore with one persistent pre-restore copy.
    pub fn with_restore(mut self) -> Self {
        self.writers.insert(Writer::Restore);
        self
    }

    /// Setup combines its own completion record with the existing writers.
    pub fn with_intro(mut self) -> Self {
        self.writers.insert(Writer::Intro);
        self
    }

    pub fn with_stock(mut self) -> Self {
        self.writers.insert(Writer::Stock);
        self
    }

    pub fn with_vehicle(mut self) -> Self {
        self.writers.insert(Writer::Vehicle);
        self
    }

    /// Observe changes and allow saving favorites and the comparison baseline.
    pub fn with_history(mut self) -> Self {
        self.writers.insert(Writer::History);
        self
    }
}

#[derive(Clone)]
pub(super) struct SettingsSource {
    #[cfg(target_os = "linux")]
    pub(super) bluetooth: Option<super::Bluetooth>,
    #[cfg(target_os = "linux")]
    pub(super) terminal: Option<super::TerminalHost>,
    #[cfg(target_os = "linux")]
    pub(super) obd: Option<super::Obd>,
    #[cfg(target_os = "linux")]
    pub(super) research: Option<Arc<super::Research>>,
    #[cfg(target_os = "linux")]
    pub(super) pairing: Option<Arc<super::Pairing>>,
    pub(super) uploads: Option<crate::upload::Uploads>,
    #[cfg(unix)]
    pub(super) assistant: Option<super::AssistantRelay>,
    #[cfg(unix)]
    pub(super) assistant_grants: Option<PathBuf>,
    #[cfg(target_os = "linux")]
    pub(super) assistant_runtime: Option<PathBuf>,
    #[cfg(target_os = "linux")]
    pub(super) assistant_commands: Option<std::sync::Arc<crate::assistant::execution::Commands>>,
    #[cfg(unix)]
    pub(super) popular: Option<std::sync::Arc<tokio::sync::Mutex<settings::popular::Service>>>,
    #[cfg(unix)]
    pub(super) network: Option<settings::network::NetworkSource>,
    #[cfg(unix)]
    pub(super) system: Option<crate::system::SystemSource>,
    #[cfg(unix)]
    pub(super) heartbeat: Option<Arc<super::Heartbeat>>,
    #[cfg(unix)]
    pub(super) diagnostics: Option<Arc<super::Diagnostics>>,
    #[cfg(unix)]
    pub(super) power: Option<Arc<super::Power>>,
    #[cfg(unix)]
    pub(super) recovery: Option<Arc<super::Recovery>>,
    #[cfg(unix)]
    pub(super) models: Option<Arc<carrot_platform::models::ModelFiles>>,
    #[cfg(unix)]
    pub(super) write_models: bool,
    #[cfg(unix)]
    pub(super) updates: Option<crate::update::Updates>,
    #[cfg(unix)]
    pub(super) write_update_policy: bool,
    #[cfg(unix)]
    pub(super) guide: Option<std::sync::Arc<carrot_platform::TrainingGuide>>,
    root: Option<Arc<SettingsRoot>>,
    pub(super) state_root: Option<PathBuf>,
    #[cfg(unix)]
    observer: Option<Arc<settings::audit::Observer>>,
}

impl SettingsSource {
    pub(super) fn new(root: Option<SettingsRoot>, state_root: Option<PathBuf>) -> Self {
        #[cfg(unix)]
        let observer = root
            .as_ref()
            .filter(|root| state_root.is_some() && root.writers.contains(&Writer::History))
            .map(|_| Arc::default());
        Self {
            #[cfg(unix)]
            popular: None,
            #[cfg(target_os = "linux")]
            bluetooth: None,
            #[cfg(target_os = "linux")]
            terminal: None,
            #[cfg(target_os = "linux")]
            obd: None,
            #[cfg(target_os = "linux")]
            research: None,
            #[cfg(target_os = "linux")]
            pairing: None,
            uploads: None,
            #[cfg(unix)]
            assistant: None,
            #[cfg(unix)]
            assistant_grants: None,
            #[cfg(target_os = "linux")]
            assistant_runtime: None,
            #[cfg(target_os = "linux")]
            assistant_commands: None,
            #[cfg(unix)]
            network: None,
            #[cfg(unix)]
            system: None,
            #[cfg(unix)]
            heartbeat: None,
            #[cfg(unix)]
            diagnostics: None,
            #[cfg(unix)]
            power: None,
            #[cfg(unix)]
            recovery: None,
            #[cfg(unix)]
            models: None,
            #[cfg(unix)]
            write_models: false,
            #[cfg(unix)]
            updates: None,
            #[cfg(unix)]
            write_update_policy: false,
            #[cfg(unix)]
            guide: None,
            root: root.map(Arc::new),
            state_root,
            #[cfg(unix)]
            observer,
        }
    }

    /// The recovery page is a site of its own.
    pub(super) fn recovers(&self) -> bool {
        #[cfg(unix)]
        return self.recovery.is_some();
        #[cfg(not(unix))]
        false
    }

    pub(super) fn supports(&self, path: &str, operation: &str) -> bool {
        match path {
            #[cfg(unix)]
            super::ASSISTANT => self.assistant.is_some(),
            #[cfg(target_os = "linux")]
            super::ASSISTANT_SETTINGS | super::ASSISTANT_TOOLS | super::ASSISTANT_DRIVE => {
                self.assistant_runtime.is_some()
            }
            #[cfg(not(target_os = "linux"))]
            super::ASSISTANT_SETTINGS | super::ASSISTANT_TOOLS | super::ASSISTANT_DRIVE => false,
            #[cfg(unix)]
            super::ASSISTANT_PROOF | super::ASSISTANT_MOVE => self.assistant_grants.is_some(),
            #[cfg(not(unix))]
            super::ASSISTANT | super::ASSISTANT_PROOF | super::ASSISTANT_MOVE => false,
            #[cfg(target_os = "linux")]
            super::BLUETOOTH => self.bluetooth.as_ref().is_some_and(|source| {
                operation == stringify!(bluetooth_status) || source.writable()
            }),
            #[cfg(not(target_os = "linux"))]
            super::BLUETOOTH => false,
            #[cfg(target_os = "linux")]
            super::OBD => self.obd.is_some(),
            #[cfg(target_os = "linux")]
            super::OBD_WATCH | super::OBD_REQUEST => {
                self.obd.as_ref().is_some_and(super::Obd::writable)
            }
            #[cfg(target_os = "linux")]
            super::STEERING_SUMMARY => self.research.is_some() && self.root.is_some(),
            #[cfg(target_os = "linux")]
            super::PAIRING => self.pairing.is_some() && self.root.is_some(),
            #[cfg(not(target_os = "linux"))]
            super::OBD
            | super::OBD_WATCH
            | super::OBD_REQUEST
            | super::STEERING_SUMMARY
            | super::PAIRING => false,
            #[cfg(unix)]
            POWER_PREVIEW | POWER_APPLY => {
                self.recovery.is_some() || (self.power.is_some() && self.root.is_some())
            }
            #[cfg(unix)]
            super::RECOVERY_PUSH => self.recovery.is_some() && self.root.is_some(),
            #[cfg(not(unix))]
            POWER_PREVIEW | POWER_APPLY | super::RECOVERY_PUSH => false,
            RECORDING => self.writer(Writer::Recording).is_some(),
            SOUND_CONFIG | SOUND_ASSET => {
                cfg!(unix) && self.root.as_ref().is_some_and(|root| root.sound.is_some())
            }
            INTRO_STATE => cfg!(unix) && self.root.is_some() && self.state_root.is_some(),
            INTRO_COMPLETE => self.writer(Writer::Intro).is_some(),
            DESTINATION if operation == stringify!(read_destination) => {
                cfg!(unix)
                    && self
                        .root
                        .as_ref()
                        .is_some_and(|root| root.navigation.is_some())
            }
            DESTINATION | DESTINATION_SEARCH | NAVIGATION_PREVIEW => {
                self.writer(Writer::Destination).is_some()
            }
            SSH_KEYS if operation == stringify!(read_ssh_keys) => cfg!(unix) && self.root.is_some(),
            #[cfg(unix)]
            SSH_KEYS | SSH_PREVIEW => self.root.as_ref().is_some_and(|root| root.ssh.is_some()),
            #[cfg(not(unix))]
            SSH_KEYS | SSH_PREVIEW => false,
            MAPBOX_TOKENS if operation == stringify!(read_mapbox) => {
                cfg!(unix) && self.root.is_some()
            }
            MAPBOX_TOKENS | MAPBOX_VALIDATE => self.writer(Writer::Mapbox).is_some(),
            VEHICLE if operation == stringify!(select_vehicle) => {
                self.writer(Writer::Vehicle).is_some()
            }
            VEHICLE => cfg!(unix) && self.root.is_some(),
            STOCK if operation == stringify!(update_stock_setting) => {
                self.writer(Writer::Stock).is_some()
            }
            STOCK
            | super::SYSTEM_STATUS
            | super::DIAGNOSTIC_REPORT
            | super::BACKUP
            | super::BACKUP_QR
            | super::BACKUP_PREVIEW => cfg!(unix) && self.root.is_some(),
            #[cfg(unix)]
            super::HEARTBEAT_STATUS => self.heartbeat.is_some(),
            #[cfg(target_os = "linux")]
            super::TERMINAL_STATUS
            | super::TERMINAL_COMMANDS
            | super::TERMINAL_RUN
            | super::TERMINAL_STREAM
            | super::SUPPORT_STREAM => self.terminal.is_some(),
            #[cfg(not(target_os = "linux"))]
            super::TERMINAL_STATUS
            | super::TERMINAL_COMMANDS
            | super::TERMINAL_RUN
            | super::TERMINAL_STREAM
            | super::SUPPORT_STREAM => false,
            #[cfg(unix)]
            super::EGPU_REPORT => self.models.is_some(),
            #[cfg(unix)]
            super::TMUX_SEND => self.diagnostics.is_some() && self.uploads.is_some(),
            #[cfg(unix)]
            super::DIAGNOSTIC_CONSOLE
            | super::TMUX_CAPTURE
            | super::TMUX_DOWNLOAD
            | super::TMUX_SAVE
            | super::DEVICE_CLOCK => self.diagnostics.is_some(),
            #[cfg(not(unix))]
            super::HEARTBEAT_STATUS
            | super::EGPU_REPORT
            | super::TMUX_SEND
            | super::DIAGNOSTIC_CONSOLE
            | super::TMUX_CAPTURE
            | super::TMUX_DOWNLOAD
            | super::TMUX_SAVE
            | super::DEVICE_CLOCK => false,
            #[cfg(unix)]
            super::MODELS | super::MODEL_RETRY => {
                self.models.is_some() && (operation == stringify!(get_models) || self.write_models)
            }
            #[cfg(not(unix))]
            super::MODELS | super::MODEL_RETRY => false,
            #[cfg(unix)]
            super::UPDATE_STATUS | super::UPDATE_WORKTREE | super::COMMIT_HISTORY => {
                self.updates.is_some()
            }
            #[cfg(unix)]
            super::UPDATE_REMOTES => self
                .updates
                .as_ref()
                .is_some_and(|u| operation == stringify!(update_remotes) || u.writable()),
            #[cfg(unix)]
            super::CHECK_UPDATE | super::REMOTE_BRANCHES => {
                self.updates.as_ref().is_some_and(|u| u.can_check())
            }
            #[cfg(unix)]
            super::APPLY_UPDATE => self.updates.as_ref().is_some_and(|u| u.writable()),
            #[cfg(unix)]
            super::SUBMIT_UPDATE => self.updates.as_ref().is_some_and(|u| u.accepts_jobs()),
            #[cfg(unix)]
            super::UPDATE_POLICY => self
                .policy_root(operation == stringify!(save_update_policy))
                .is_some(),
            #[cfg(not(unix))]
            super::UPDATE_STATUS
            | super::UPDATE_WORKTREE
            | super::UPDATE_REMOTES
            | super::REMOTE_BRANCHES
            | super::CHECK_UPDATE
            | super::COMMIT_HISTORY
            | super::APPLY_UPDATE
            | super::SUBMIT_UPDATE
            | super::UPDATE_POLICY => false,
            #[cfg(unix)]
            STOCK_NETWORK => self.network.is_some(),
            #[cfg(unix)]
            GUIDE_PAGE => self.guide.is_some(),
            #[cfg(not(unix))]
            STOCK_NETWORK | GUIDE_PAGE => false,
            #[cfg(unix)]
            POPULAR | POPULAR_REFRESH => self.popular.is_some(),
            #[cfg(not(unix))]
            POPULAR | POPULAR_REFRESH => false,
            PROFILES if operation == stringify!(manage_setting_profile) => {
                self.writer(Writer::Profiles).is_some()
            }
            PROFILES | PROFILE_DETAIL | SETTINGS_AUDIT | SETTINGS_HISTORY => {
                cfg!(unix) && self.root.is_some() && self.state_root.is_some()
            }
            SETTINGS_BASELINE | SETTINGS_FAVORITES => self.writer(Writer::History).is_some(),
            BACKUP_PREVIOUS | BACKUP_RESTORE => self.writer(Writer::Restore).is_some(),
            PROFILE_APPLY => self.writer(Writer::Profiles).is_some(),
            SETTING_VALUE => self.edit_root().is_some(),
            SETTING_UNIT | UNIT_IMPORT => {
                self.writer(Writer::Settings).is_some() && self.state_root.is_some()
            }
            _ => true,
        }
    }

    #[cfg(unix)]
    pub(super) fn policy_root(&self, write: bool) -> Option<&PathBuf> {
        self.state_root
            .as_ref()
            .filter(|_| !write || self.write_update_policy)
    }

    #[cfg(target_os = "linux")]
    pub(super) fn can_edit(&self, name: &str) -> bool {
        self.writer(Writer::Settings).is_some()
            || (name == carrot_platform::BRIGHTNESS_KEY
                && self.writer(Writer::Brightness).is_some())
    }

    fn edit_root(&self) -> Option<&SettingsRoot> {
        self.writer(Writer::Settings)
            .or_else(|| self.writer(Writer::Brightness))
    }

    fn writer(&self, writer: Writer) -> Option<&SettingsRoot> {
        if !cfg!(unix)
            || (matches!(
                writer,
                Writer::Profiles | Writer::History | Writer::Restore | Writer::Intro
            ) && self.state_root.is_none())
        {
            return None;
        }
        self.root
            .as_deref()
            .filter(|root| root.writers.contains(&writer))
            .filter(|root| {
                writer != Writer::Intro
                    || [Writer::Settings, Writer::Vehicle, Writer::Restore]
                        .iter()
                        .all(|grant| root.writers.contains(grant))
            })
    }

    #[cfg(unix)]
    pub(super) fn params(&self) -> Result<Params, ErrorCode> {
        let root = self.root.as_deref().ok_or(ErrorCode::Unavailable)?;
        Params::open(&root.dir, &root.prefix).map_err(|_| ErrorCode::Unavailable)
    }

    #[cfg(unix)]
    fn read_files(&self) -> Result<StateFiles, ErrorCode> {
        StateFiles::read_only(self.state_root.as_deref().ok_or(ErrorCode::Unavailable)?)
            .map_err(|_| ErrorCode::Unavailable)
    }

    #[cfg(unix)]
    fn write_files(&self, writer: Writer) -> Result<StateFiles, ErrorCode> {
        self.writer(writer).ok_or(ErrorCode::Unavailable)?;
        StateFiles::open(self.state_root.as_deref().ok_or(ErrorCode::Unavailable)?)
            .map_err(|_| ErrorCode::Unavailable)
    }

    #[cfg(unix)]
    fn snapshot_files(&self) -> Result<StateFiles, ErrorCode> {
        if self.observer.is_some() {
            self.write_files(Writer::History)
        } else {
            self.read_files()
        }
    }

    #[cfg(unix)]
    fn observe(
        &self,
        files: &StateFiles,
        scope: Option<&str>,
        data: &SettingsSnapshot,
        source: &str,
    ) -> bool {
        self.observer
            .as_ref()
            .is_none_or(|observer| observer.observe(files, scope, &data.values, source).is_ok())
    }

    /// The device-tree model, when the host lets this server read it.
    #[cfg(unix)]
    pub(super) fn device_type(&self) -> Option<Result<String, carrot_platform::ReadError>> {
        self.root
            .as_ref()
            .and_then(|root| root.device_identity_root.as_deref())
            .map(carrot_platform::SystemFiles::device_type_at)
            .or_else(|| {
                self.system
                    .as_ref()
                    .map(crate::system::SystemSource::device_type)
            })
    }

    fn read(self) -> Option<SettingsSnapshot> {
        if self.root.is_none() {
            return settings::snapshot(String::new(), false, 4);
        }
        #[cfg(unix)]
        {
            let editable = self.edit_root().is_some();
            let files = self.snapshot_files().ok();
            let (mut data, scope) = settings::read(&self.params().ok()?, editable)?;
            if self.writer(Writer::Settings).is_none() {
                data.versions
                    .retain(|key, _| key == carrot_platform::BRIGHTNESS_KEY);
            }
            if let Some(files) = files {
                if self.writer(Writer::Settings).is_some()
                    && let Ok(mut units) = files.unit_indices()
                {
                    units.retain(|key, _| settings::edit::unit_enabled(&data, key));
                    data.unit_indices = Some(units);
                    data.unit_cycle = Some(StateFiles::UNIT_CYCLE.to_vec());
                }
                self.observe(&files, scope.as_deref(), &data, "device");
                data.profile = settings::profiles::active(&files, &data);
                data.history_restarted = settings::history::restarted(&files);
                if let Ok(mut favorites) = files.favorites() {
                    favorites.retain(|key| data.items.contains_key(key));
                    data.favorites = Some(favorites);
                    data.can_customize = self.observer.is_some();
                }
            }
            let params = self.params().ok()?;
            let facts = params.vehicle_facts();
            let device = self.device_type().and_then(Result::ok).unwrap_or_default();
            settings::set_aside_unused(&mut data, facts.as_deref(), &device);
            settings::observe_found(&mut data, &params);
            Some(data)
        }
        #[cfg(not(unix))]
        {
            None
        }
    }

    #[cfg(unix)]
    fn audit(self, save: Option<SaveBaseline>) -> Result<SettingsAudit, ErrorCode> {
        let editable = self.observer.is_some();
        if save.is_some() && !editable {
            return Err(ErrorCode::Unavailable);
        }
        let files = self.snapshot_files()?;
        let (data, scope) = settings::read(&self.params()?, false).ok_or(ErrorCode::Unavailable)?;
        self.observe(&files, scope.as_deref(), &data, "device");
        settings::audit::inspect(&files, scope, data.values, editable, save)
    }

    #[cfg(unix)]
    fn history(self, filter: settings::history::Filter) -> Result<SettingsHistory, ErrorCode> {
        let files = self.snapshot_files()?;
        let (data, scope) = settings::read(&self.params()?, false).ok_or(ErrorCode::Unavailable)?;
        let recorded = self.observe(&files, scope.as_deref(), &data, "device");
        let history = settings::history::query(&files, scope.as_deref(), &data.values, &filter)
            .map_err(|_| ErrorCode::Unavailable)?;
        Ok(SettingsHistory {
            recorded,
            ..history
        })
    }

    #[cfg(unix)]
    fn favorite(self, patch: FavoritePatch) -> Result<SettingFavorites, ErrorCode> {
        let files = self.write_files(Writer::History)?;
        let car = self.params()?.vehicle_context();
        let data = settings::snapshot(car.brand, car.ray_pedal_control, car.max_gap_levels)
            .ok_or(ErrorCode::Unavailable)?;
        if !data.items.contains_key(&patch.name) {
            return Err(ErrorCode::InvalidRequest);
        }
        let mut favorites =
            files
                .set_favorite(&patch.name, patch.favorite)
                .map_err(|e| match e {
                    carrot_platform::ReadError::InvalidPatch => ErrorCode::InvalidRequest,
                    _ => ErrorCode::Unavailable,
                })?;
        favorites.retain(|key| data.items.contains_key(key));
        Ok(SettingFavorites { favorites })
    }
}

/// Vehicle-filtered settings and known device values. Omitted values are unknown.
#[cfg_attr(feature = "openapi", utoipa::path(get, path = SETTINGS, responses(
    (status = 200, description = "Settings and available edit versions", body = SettingsSnapshot),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn settings_snapshot(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
    headers: HeaderMap,
) -> Response {
    let gzip = encoding::gzip(&headers);
    match tokio::task::spawn_blocking(move || source.read().and_then(|data| catalog(&data, gzip)))
        .await
    {
        Ok(Some(response)) => response,
        _ => failure(id, StatusCode::SERVICE_UNAVAILABLE, ErrorCode::Unavailable),
    }
}

/// Most of this answer is catalog text. Over Wi-Fi it takes longer to send than to compress.
fn catalog(data: &SettingsSnapshot, gzip: bool) -> Option<Response> {
    let vary = (header::VARY, HeaderValue::from_static("accept-encoding"));
    if !gzip {
        return Some(([vary], Json(data)).into_response());
    }
    let mut encoder = GzEncoder::new(Vec::with_capacity(128 * 1024), Compression::fast());
    encoder.write_all(&serde_json::to_vec(data).ok()?).ok()?;
    let headers = [
        vary,
        (
            header::CONTENT_TYPE,
            HeaderValue::from_static("application/json"),
        ),
        (header::CONTENT_ENCODING, HeaderValue::from_static("gzip")),
    ];
    Some((headers, encoder.finish().ok()?).into_response())
}

/// Replace one versioned catalog setting and return its verified stored value.
#[cfg_attr(feature = "openapi", utoipa::path(patch, path = SETTING_VALUE,
    request_body = SettingPatch, responses(
    (status = 200, description = "Re-read setting", body = SavedSetting),
    (status = 409, description = "Stale version. Read the snapshot again.", body = ApiError, content_type = "application/problem+json"),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn update_setting(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
    LocalPeer(local): LocalPeer,
    changes: Result<Json<SettingPatch>, JsonRejection>,
) -> Response {
    let patch = match changes {
        Ok(Json(data)) => data,
        Err(error) => return super::invalid_json(id, error),
    };
    #[cfg(unix)]
    {
        if !local && settings::edit::enables_research(&patch) {
            return failure(id, StatusCode::FORBIDDEN, ErrorCode::Forbidden);
        }
        execute(id, move || source.save(patch)).await
    }
    #[cfg(not(unix))]
    unsupported(id, (source, local, patch))
}

#[cfg_attr(feature = "openapi", utoipa::path(get, path = SETTINGS_AUDIT, responses(
    (status = 200, description = "Known values compared with the vehicle baseline", body = SettingsAudit),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn settings_audit(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
) -> Response {
    #[cfg(unix)]
    return execute(id, move || source.audit(None)).await;
    #[cfg(not(unix))]
    unsupported(id, source)
}

#[cfg(unix)]
fn history_filter(query: Option<&str>) -> Option<settings::history::Filter> {
    use settings::history::{Filter, MAX_CHANGES, source};
    let mut filter = Filter {
        name: None,
        source: None,
        limit: 50,
    };
    // Names and sources are plain ASCII words, so nothing needs decoding.
    let mut seen = BTreeSet::new();
    for field in query
        .unwrap_or_default()
        .split('&')
        .filter(|f| !f.is_empty())
    {
        let (key, value) = field.split_once('=')?;
        let word = (1..=128).contains(&value.len())
            && value
                .bytes()
                .all(|b| b.is_ascii_alphanumeric() || b == b'_');
        if !word || !seen.insert(key) {
            return None;
        }
        match key {
            "name" => filter.name = Some(value.into()),
            "source" if source(value) == value => filter.source = Some(value.into()),
            "limit" => {
                filter.limit = value
                    .parse()
                    .ok()
                    .filter(|n| (1..=MAX_CHANGES).contains(n))?;
            }
            _ => return None,
        }
    }
    Some(filter)
}

/// Recorded changes and the check of the log that holds them.
#[cfg_attr(feature = "openapi", utoipa::path(get, path = SETTINGS_HISTORY, params(
    ("name" = Option<String>, Query, description = "One setting"),
    ("source" = Option<String>, Query, description = "One recorded source"),
    ("limit" = Option<u32>, Query, minimum = 1, maximum = 500, description = "Newest changes to return. 50 by default.")
), responses(
    (status = 200, description = "Changes for this vehicle, newest first", body = SettingsHistory),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn settings_history(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
    axum::extract::RawQuery(query): axum::extract::RawQuery,
) -> Response {
    #[cfg(unix)]
    {
        let Some(filter) = history_filter(query.as_deref()) else {
            return failure(id, StatusCode::BAD_REQUEST, ErrorCode::InvalidRequest);
        };
        execute(id, move || source.history(filter)).await
    }
    #[cfg(not(unix))]
    unsupported(id, (source, query))
}

#[cfg_attr(feature = "openapi", utoipa::path(post, path = SETTINGS_BASELINE, request_body = SaveBaseline, responses(
    (status = 200, description = "Current settings saved as the comparison reference", body = SettingsAudit),
    (status = 409, description = "Values or reference changed", body = ApiError, content_type = "application/problem+json"),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn save_settings_baseline(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
    patch: Result<Json<SaveBaseline>, JsonRejection>,
) -> Response {
    let patch = match patch {
        Ok(Json(data)) => data,
        Err(error) => return super::invalid_json(id, error),
    };
    if patch.expected_revision.is_empty() {
        return failure(id, StatusCode::BAD_REQUEST, ErrorCode::InvalidRequest);
    }
    #[cfg(unix)]
    return execute(id, move || source.audit(Some(patch))).await;
    #[cfg(not(unix))]
    unsupported(id, (source, patch))
}

#[cfg_attr(feature = "openapi", utoipa::path(patch, path = SETTINGS_FAVORITES, request_body = FavoritePatch, responses(
    (status = 200, description = "Visible favorites after changing one item", body = SettingFavorites),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn set_setting_favorite(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
    patch: Result<Json<FavoritePatch>, JsonRejection>,
) -> Response {
    let patch = match patch {
        Ok(Json(data)) => data,
        Err(error) => return super::invalid_json(id, error),
    };
    #[cfg(unix)]
    return execute(id, move || source.favorite(patch)).await;
    #[cfg(not(unix))]
    unsupported(id, (source, patch))
}

#[cfg(any(unix, feature = "openapi"))]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[cfg_attr(feature = "openapi", schema(value_type = String, format = Binary))]
struct Png(Vec<u8>);

#[cfg(any(unix, feature = "openapi"))]
impl IntoResponse for Png {
    fn into_response(self) -> Response {
        ([(axum::http::header::CONTENT_TYPE, "image/png")], self.0).into_response()
    }
}

#[cfg(not(unix))]
fn unsupported(id: RequestId, _input: impl Sized) -> Response {
    failure(id, StatusCode::SERVICE_UNAVAILABLE, ErrorCode::Unavailable)
}

#[cfg(unix)]
fn https_config(
    user_agent: &'static str,
) -> ureq::config::ConfigBuilder<ureq::typestate::AgentScope> {
    use std::time::Duration;
    ureq::Agent::config_builder()
        .user_agent(user_agent)
        .https_only(true)
        .proxy(None)
        .max_redirects(0)
        .http_status_as_error(false)
        .timeout_connect(Some(Duration::from_secs(3)))
        .timeout_global(Some(Duration::from_secs(8)))
}

#[cfg(unix)]
pub(super) async fn execute<T: serde::Serialize + Send + 'static>(
    id: RequestId,
    task: impl FnOnce() -> Result<T, ErrorCode> + Send + 'static,
) -> Response {
    let result = tokio::task::spawn_blocking(task)
        .await
        .unwrap_or(Err(ErrorCode::Unavailable));
    respond(id, result)
}

#[cfg(unix)]
pub(super) fn respond<T: serde::Serialize>(
    id: RequestId,
    result: Result<T, ErrorCode>,
) -> Response {
    match result {
        Ok(data) => Json(data).into_response(),
        Err(code) => request_error(id, code),
    }
}

#[cfg(unix)]
fn write_error(error: carrot_platform::WriteError) -> ErrorCode {
    use carrot_platform::WriteError;
    match error {
        WriteError::Forbidden => ErrorCode::Forbidden,
        WriteError::Conflict => ErrorCode::Conflict,
        WriteError::Unavailable => ErrorCode::Unavailable,
    }
}

#[cfg(unix)]
pub(super) fn request_error(id: RequestId, code: ErrorCode) -> Response {
    let status = match code {
        ErrorCode::NotFound => StatusCode::NOT_FOUND,
        ErrorCode::InvalidRequest => StatusCode::BAD_REQUEST,
        ErrorCode::Forbidden => StatusCode::FORBIDDEN,
        ErrorCode::Conflict => StatusCode::CONFLICT,
        _ => StatusCode::SERVICE_UNAVAILABLE,
    };
    failure(id, status, code)
}
