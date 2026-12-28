mod access;
mod android;
mod assistant;
#[cfg(unix)]
pub use crate::assistant::AssistantRelay;
use assistant::*;
mod backup;
mod bluetooth;
mod commands;
use commands::*;
mod dashcam;
mod diagnostics;
mod support;
use support::*;
mod terminal;
#[cfg(target_os = "linux")]
pub use crate::{remote::Remote, terminal::Terminal};
use terminal::*;
#[cfg(unix)]
mod maintenance;
#[cfg(unix)]
pub use crate::diagnostics::Diagnostics;
#[cfg(unix)]
pub use crate::heartbeat::Heartbeat;
#[cfg(unix)]
pub use crate::power::Power;
#[cfg(unix)]
pub use crate::recovery::Recovery;
use diagnostics::*;
pub use feeds::FeedHub;
use feeds::*;
#[cfg(unix)]
pub use maintenance::{Maintenance, Running};
mod feeds;
#[cfg(unix)]
mod file_range;
mod job_routes;
mod models;
mod navi;
mod obd;
#[cfg(target_os = "linux")]
pub use crate::obd::Obd;
use obd::*;
mod pairing;
mod preferences;
mod recordings;
mod recovery;
mod research;
use crate::dashcam::recordings::RecordingLibrary;
#[cfg(target_os = "linux")]
pub use crate::pairing::Pairing;
#[cfg(target_os = "linux")]
pub use crate::research::Research;
use pairing::*;
use recordings::*;
use recovery::*;
use research::*;
mod road;
mod settings;
mod static_files;
pub(crate) mod stream;
mod system;
mod update;
mod upload;
#[cfg(unix)]
pub use crate::upload::UploadConfig;
use crate::upload::Uploads;
use upload::*;
mod vision;
#[cfg(target_os = "linux")]
pub use crate::bluetooth::Bluetooth;
pub use crate::dashcam::Dashcam;
use crate::jobs::JobStore;
#[cfg(unix)]
pub use crate::settings::network::NetworkSource;
#[cfg(unix)]
pub use crate::settings::popular::PopularConfig;
pub use access::Access;
use access::Policy;
use backup::*;
use bluetooth::*;
use dashcam::*;
use job_routes::*;
use models::*;
pub use navi::NaviHub;
use navi::*;
use preferences::*;
pub use road::RoadHub;
use road::*;
pub use settings::SettingsRoot;
use settings::*;
use std::sync::atomic::{AtomicU64, Ordering};
use stream::*;
use system::*;
use update::*;
pub use vision::VisionRelay;

use axum::{
    Extension, Json, Router,
    extract::{DefaultBodyLimit, FromRequestParts, Path, Request},
    http::{HeaderValue, StatusCode, header, request::Parts},
    middleware::{self, Next},
    response::{IntoResponse, Response},
    routing::{delete, get, patch, post},
};
use carrot_protocol::{ApiError, Capabilities, ErrorCode, Health, PROTOCOL_VERSION};

const BUILD_ID: &str = match option_env!("CARROT_WEB_BUILD_ID") {
    Some(id) => id,
    None => "local",
};
const HEALTH: &str = "/api/v1/health";
const CAPABILITIES: &str = "/api/v1/capabilities";

/// Process liveness only. This does not indicate device readiness.
#[cfg_attr(feature = "openapi", utoipa::path(get, path = HEALTH, responses(
    (status = 200, description = "Running build", body = Health),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
async fn health() -> Json<Health> {
    Json(Health {
        server_build_id: BUILD_ID.into(),
    })
}

/// Version and available operations. Clients must ignore unknown features.
#[cfg_attr(feature = "openapi", utoipa::path(get, path = CAPABILITIES, responses(
    (status = 200, description = "Server capabilities", body = Capabilities),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
async fn capabilities(
    Extension(root): Extension<PreferencesRoot>,
    Extension(source): Extension<SettingsSource>,
    Extension(jobs): Extension<JobStore>,
    Extension(logs): Extension<LogSources>,
    Extension(navi): Extension<Option<NaviHub>>,
    Extension(feeds): Extension<Option<FeedHub>>,
    (Extension(road), Extension(Cabin(cabin))): (Extension<Option<RoadHub>>, Extension<Cabin>),
) -> Json<Capabilities> {
    Json(Capabilities {
        protocol_version: PROTOCOL_VERSION,
        server_build_id: BUILD_ID.into(),
        supported_features: OPERATIONS
            .iter()
            .filter(|(path, name)| match *path {
                WEB_SETTINGS | UPLOAD_PREFERENCE => root
                    .directory(matches!(
                        *name,
                        stringify!(update_preferences) | stringify!(reset_upload_preference)
                    ))
                    .is_some(),
                UPLOAD_TARGET | UPLOAD_TEST => source.uploads.is_some(),
                UPLOAD_PREVIEW | UPLOAD_START | UPLOAD_DETAIL | UPLOAD_RETRY => {
                    source.uploads.as_ref().is_some_and(Uploads::can_send)
                }
                CANCEL_JOB | FINISHED_JOBS | JOB_NOTICE => jobs.writable(),
                DASHCAM_ROUTES
                | DASHCAM_SEGMENTS
                | DASHCAM_SOURCES
                | DASHCAM_FILE
                | DASHCAM_DOWNLOAD_PREVIEW
                | DASHCAM_DOWNLOAD => logs.dashcam.is_some(),
                DASHCAM_RECENT => logs.dashcam.as_ref().is_some_and(|source| {
                    source.recent_enabled(*name == stringify!(mark_dashcam_recent))
                }),
                DASHCAM_THUMBNAIL | DASHCAM_PREVIEW | DASHCAM_VIDEO => {
                    logs.dashcam.is_some() && logs.media_enabled()
                }
                RECORDINGS | RECORDING_INFO | RECORDING_VIDEO | RECORDING_DOWNLOAD => {
                    logs.recordings.is_some()
                }
                RECORDING_THUMBNAIL => logs.recordings.is_some() && logs.media_enabled(),
                RECORDING_DELETE => logs
                    .recordings
                    .as_ref()
                    .is_some_and(|library| library.writable),
                NAVI_STATE | NAVI_MEDIA | NAVI_STATUS | NAVI_DIAGNOSTIC => navi.is_some(),
                DATA | DATA_SERVICES => feeds.is_some(),
                ROAD_VIDEO => road.is_some(),
                DRIVER_CAMERA => cabin.is_some(),
                _ => true,
            })
            .filter(|(path, name)| source.supports(path, name))
            .map(|(_, name)| (*name).to_owned())
            .collect(),
    })
}

#[derive(Clone, Copy)]
struct RequestId(u64);

/// Keep path decoding and extraction failures in ApiError for every parameter shape.
struct ApiPath<T = String>(RequestId, T);

impl<S: Send + Sync, T: serde::de::DeserializeOwned + Send> FromRequestParts<S> for ApiPath<T> {
    type Rejection = Response;

    async fn from_request_parts(parts: &mut Parts, state: &S) -> Result<Self, Self::Rejection> {
        let Extension(id) = Extension::<RequestId>::from_request_parts(parts, state)
            .await
            .map_err(IntoResponse::into_response)?;
        // Axum rejects invalid UTF-8 but leaves incomplete or non-hex escapes literal.
        let valid = parts.uri.path().split('%').skip(1).all(|tail| {
            tail.as_bytes()
                .first_chunk::<2>()
                .is_some_and(|pair| pair.iter().all(u8::is_ascii_hexdigit))
        });
        if valid && let Ok(Path(value)) = Path::<T>::from_request_parts(parts, state).await {
            return Ok(Self(id, value));
        }
        Err(failure(
            id,
            StatusCode::BAD_REQUEST,
            ErrorCode::InvalidRequest,
        ))
    }
}

async fn response_headers(mut request: Request, next: Next) -> Response {
    static SEQUENCE: AtomicU64 = AtomicU64::new(1);
    let id = RequestId(SEQUENCE.fetch_add(1, Ordering::Relaxed));
    request.extensions_mut().insert(id);
    let mut response = next.run(request).await;
    response
        .headers_mut()
        .entry(header::CACHE_CONTROL)
        .or_insert(HeaderValue::from_static("no-store"));
    response.headers_mut().insert("x-request-id", id.0.into());
    response
}

fn invalid_json(id: RequestId, error: axum::extract::rejection::JsonRejection) -> Response {
    let status = match error.status() {
        StatusCode::PAYLOAD_TOO_LARGE => StatusCode::PAYLOAD_TOO_LARGE,
        _ => StatusCode::BAD_REQUEST,
    };
    failure(id, status, ErrorCode::InvalidRequest)
}

fn failure(id: RequestId, status: StatusCode, code: ErrorCode) -> Response {
    problem_response(id, status, code, None)
}

fn problem_response(
    id: RequestId,
    status: StatusCode,
    code: ErrorCode,
    result: Option<carrot_protocol::ApplyResult>,
) -> Response {
    let problem = ApiError {
        problem_type: "about:blank".into(),
        title: status.canonical_reason().unwrap_or("Unknown status").into(),
        status: status.as_u16(),
        detail: None,
        code,
        request_id: id.0.to_string(),
        result,
    };
    (
        status,
        [(header::CONTENT_TYPE, "application/problem+json")],
        Json(problem),
    )
        .into_response()
}

async fn not_found(Extension(id): Extension<RequestId>) -> Response {
    failure(id, StatusCode::NOT_FOUND, ErrorCode::NotFound)
}

async fn method_not_allowed(Extension(id): Extension<RequestId>) -> Response {
    failure(
        id,
        StatusCode::METHOD_NOT_ALLOWED,
        ErrorCode::MethodNotAllowed,
    )
}

// Keep discovery, routing and the build-only OpenAPI exporter in lockstep.
macro_rules! routes {
    ($($method:ident $path:ident => $handler:ident : $policy:ident),+ $(,)?) => {
        const OPERATIONS: &[(&str, &str)] = &[$(($path, stringify!($handler))),+];

        #[cfg(feature = "openapi")]
        #[derive(utoipa::OpenApi)]
        #[openapi(info(title = "Carrot Web"), paths($($handler),+),
            components(schemas(carrot_protocol::stream::StreamFrame, carrot_protocol::drive::RoadVideoEvent,
            carrot_protocol::terminal::TerminalControl, carrot_protocol::terminal::TerminalEvent,
            carrot_protocol::support::SupportOwnerCommand, carrot_protocol::support::SupportOwnerEvent,
            carrot_protocol::support::SupportGuestCommand, carrot_protocol::support::SupportGuestEvent)))]
        pub struct ApiDoc;

        fn api(access: Access) -> Router {
            Router::new()$(.route($path, {
                let route = access.guard(Policy::$policy, $method($handler));
                if matches!($path, PROFILES | PROFILE_APPLY) {
                    // A complete selection can exceed the single-key request budget.
                    route.layer(DefaultBodyLimit::max(16 * 1024))
                } else if $path == ASSISTANT_DRIVE {
                    route.layer(DefaultBodyLimit::max(2048))
                } else if $path == BLUETOOTH {
                    route.layer(DefaultBodyLimit::max(32 * 1024))
                } else if matches!($path, UPLOAD_PREVIEW | UPLOAD_START) {
                    route.layer(DefaultBodyLimit::max(64 * 1024))
                } else if $path == NAVI_DIAGNOSTIC {
                    route.layer(DefaultBodyLimit::max(navi::DIAGNOSTIC_LIMIT))
                } else if matches!($path, BACKUP_PREVIEW | BACKUP_RESTORE | INTRO_COMPLETE) {
                    // Allow escaping a 1 MiB backup inside the JSON request.
                    route.layer(DefaultBodyLimit::max(2 * 1024 * 1024))
                } else { route }
            }))+
        }
    };
}

routes!(
    get HEALTH => health: Read,
    post ASSISTANT => assistant_connection: Maintenance,
    post ASSISTANT_PROOF => assistant_proof: Maintenance,
    post ASSISTANT_MOVE => assistant_move: Maintenance,
    post ASSISTANT_SETTINGS => assistant_settings: Maintenance,
    post ASSISTANT_TOOLS => assistant_tools: Maintenance,
    post ASSISTANT_DRIVE => assistant_drive: Maintenance,
    get CAPABILITIES => capabilities: Read,
    get STREAM => stream: Stream,
    get DATA => data_stream: Program,
    get DATA_SERVICES => data_services: Read,
    get TERMINAL_STATUS => terminal_status: Read,
    get TERMINAL_COMMANDS => terminal_commands: Read,
    post TERMINAL_RUN => run_terminal_command: Maintenance,
    get TERMINAL_STREAM => terminal_stream: Stream,
    get SUPPORT_STREAM => support_stream: Stream,
    get ROAD_VIDEO => road_video: Stream,
    get DRIVER_CAMERA => driver_camera: Stream,
    post PAIRING => pair_device: Maintenance,
    get OBD => obd_status: Read,
    post OBD_WATCH => watch_obd_ecu: Maintenance,
    post OBD_REQUEST => request_obd_read: Maintenance,
    get BLUETOOTH => bluetooth_status: Read,
    post BLUETOOTH => change_bluetooth: Maintenance,
    get UPLOAD_TARGET => read_upload_target: Read,
    patch UPLOAD_TARGET => update_upload_target: Maintenance,
    post UPLOAD_TEST => test_upload_target: Maintenance,
    post UPLOAD_PREVIEW => preview_log_upload: Maintenance,
    post UPLOAD_START => start_log_upload: Maintenance,
    get UPLOAD_DETAIL => read_log_upload: Read,
    post UPLOAD_RETRY => retry_log_upload: Maintenance,
    get DASHCAM_ROUTES => read_dashcam_routes: Read,
    get DASHCAM_SEGMENTS => read_dashcam_segments: Read,
    get DASHCAM_SOURCES => read_dashcam_sources: Read,
    get DASHCAM_FILE => read_dashcam_file: Read,
    get DASHCAM_DOWNLOAD_PREVIEW => preview_dashcam_download: Read,
    get DASHCAM_DOWNLOAD => download_dashcam: Read,
    get DASHCAM_RECENT => read_dashcam_recent: Read,
    patch DASHCAM_RECENT => mark_dashcam_recent: Maintenance,
    get DASHCAM_THUMBNAIL => dashcam_thumbnail: Read,
    get DASHCAM_PREVIEW => dashcam_preview: Read,
    get DASHCAM_VIDEO => dashcam_video: Read,
    get RECORDINGS => read_screen_recordings: Read,
    get RECORDING_INFO => read_screen_recording_info: Read,
    get RECORDING_THUMBNAIL => screen_recording_thumbnail: Read,
    get RECORDING_VIDEO => play_screen_recording: Read,
    get RECORDING_DOWNLOAD => download_screen_recording: Read,
    delete RECORDING_DELETE => delete_screen_recording: Maintenance,
    patch RECORDING => request_recording: Maintenance,
    get SOUND_CONFIG => read_sound_config: Read,
    get SOUND_ASSET => read_sound_asset: Read,
    get NAVI_STATE => navi_state: Stream,
    get NAVI_MEDIA => navi_media: Stream,
    get NAVI_STATUS => navi_status: Read,
    post NAVI_DIAGNOSTIC => navi_diagnostic: Maintenance,
    get DESTINATION => read_destination: Read,
    patch DESTINATION => save_destination: Maintenance,
    post DESTINATION_SEARCH => search_destination: Maintenance,
    get NAVIGATION_PREVIEW => navigation_preview: Read,
    get SSH_KEYS => read_ssh_keys: Read,
    post SSH_PREVIEW => preview_ssh_keys: Maintenance,
    patch SSH_KEYS => change_ssh_keys: Maintenance,
    get MAPBOX_TOKENS => read_mapbox: Read,
    patch MAPBOX_TOKENS => save_mapbox: Maintenance,
    post MAPBOX_VALIDATE => check_mapbox: Maintenance,
    get SETTINGS => settings_snapshot: Read,
    get INTRO_STATE => intro_state: Read,
    post INTRO_COMPLETE => complete_intro: Maintenance,
    get HEARTBEAT_STATUS => heartbeat_status: Read,
    get SYSTEM_STATUS => system_status: Read,
    get DIAGNOSTIC_REPORT => diagnostic_report: Read,
    get EGPU_REPORT => egpu_report: Read,
    post DIAGNOSTIC_CONSOLE => run_diagnostic: Maintenance,
    post TMUX_CAPTURE => capture_tmux: Maintenance,
    post TMUX_SAVE => save_tmux: Maintenance,
    get TMUX_DOWNLOAD => download_tmux: Read,
    post TMUX_SEND => send_tmux: Maintenance,
    get DEVICE_CLOCK => read_clock: Read,
    post DEVICE_CLOCK => sync_clock: Maintenance,
    post POWER_PREVIEW => preview_power: Maintenance,
    post POWER_APPLY => apply_power: Maintenance,
    get RECOVERY_PUSH => recovery_push: Read,
    patch RECOVERY_PUSH => save_recovery_push: Maintenance,
    post STEERING_SUMMARY => export_steering_summary: Maintenance,
    get BACKUP => download_backup: Read,
    get BACKUP_QR => get_backup_qr: Read,
    post BACKUP_PREVIEW => preview_backup: Maintenance,
    get BACKUP_PREVIOUS => previous_backup: Read,
    post BACKUP_RESTORE => restore_backup: Maintenance,
    get MODELS => get_models: Read,
    patch MODELS => select_model: Maintenance,
    post MODEL_RETRY => retry_model: Maintenance,
    get UPDATE_STATUS => update_status: Read,
    get UPDATE_WORKTREE => update_worktree: Read,
    post REMOTE_BRANCHES => remote_branches: Maintenance,
    get UPDATE_REMOTES => update_remotes: Read,
    post UPDATE_REMOTES => save_update_remote: Maintenance,
    post CHECK_UPDATE => check_update: Maintenance,
    post COMMIT_HISTORY => commit_history: Maintenance,
    post APPLY_UPDATE => apply_update: Maintenance,
    post SUBMIT_UPDATE => submit_update: Maintenance,
    get UPDATE_POLICY => update_policy: Read,
    patch UPDATE_POLICY => save_update_policy: Maintenance,
    get STOCK => get_stock_settings: Read,
    get VEHICLE => vehicle_selection: Read,
    patch VEHICLE => select_vehicle: Maintenance,
    patch STOCK => update_stock_setting: Maintenance,
    get STOCK_NETWORK => get_stock_network: Read,
    post STOCK_NETWORK => refresh_stock_network: Maintenance,
    get GUIDE_PAGE => get_guide_page: Read,
    get POPULAR => setting_popular_values: Read,
    post POPULAR_REFRESH => refresh_setting_popular_values: Maintenance,
    get PROFILES => setting_profiles: Read,
    get PROFILE_DETAIL => preview_setting_profile: Read,
    post PROFILES => manage_setting_profile: Maintenance,
    post PROFILE_APPLY => apply_setting_profile: Maintenance,
    get SETTINGS_AUDIT => settings_audit: Read,
    get SETTINGS_HISTORY => settings_history: Read,
    post SETTINGS_BASELINE => save_settings_baseline: Maintenance,
    patch SETTINGS_FAVORITES => set_setting_favorite: Maintenance,
    patch SETTING_VALUE => update_setting: Maintenance,
    patch SETTING_UNIT => update_setting_unit: Maintenance,
    post UNIT_IMPORT => import_setting_units: Maintenance,
    get WEB_SETTINGS => read_preferences: Read,
    patch WEB_SETTINGS => update_preferences: Maintenance,
    get UPLOAD_PREFERENCE => read_upload_preference: Read,
    delete UPLOAD_PREFERENCE => reset_upload_preference: Maintenance,
    get JOBS => list_jobs: Read,
    post JOB_NOTICE => record_job_notice: Maintenance,
    get JOB => get_job: Read,
    post CANCEL_JOB => cancel_job: Maintenance,
    delete FINISHED_JOBS => clear_finished_jobs: Maintenance,
);

pub fn router(access: Access) -> Router {
    router_with_jobs(access, JobStore::memory())
}

pub fn router_with_jobs(access: Access, jobs: JobStore) -> Router {
    router_with_services(access, jobs, None, None, Default::default())
}

/// Only a trusted host can supply a settings root. Standalone preflight is read-isolated.
pub fn router_with_services(
    access: Access,
    jobs: JobStore,
    data_root: Option<std::path::PathBuf>,
    params: Option<SettingsRoot>,
    telemetry: crate::telemetry::Telemetry,
) -> Router {
    let source = SettingsSource::new(params, data_root.clone());
    assemble(
        access,
        jobs,
        PreferencesRoot::new(data_root, false),
        source,
        telemetry,
        VideoSources::default(),
    )
}

/// The host selects independent data sources. None are opened by standalone preflight.
#[cfg(unix)]
#[derive(Default)]
pub struct HostSources {
    /// Sharing the data directory does not enable either writer.
    pub write_preferences: bool,
    pub write_update_policy: bool,
    /// Allow comparison with the configured upstream.
    pub check_remote: bool,
    pub popular: Option<PopularConfig>,
    /// Boot identity root. Without it popular values are only collected on demand.
    pub popular_boot_root: Option<std::path::PathBuf>,
    pub heartbeat: Option<Heartbeat>,
    /// Host-owned relay for account pairing. Also allows revoking this browser's own grants.
    pub assistant: Option<AssistantRelay>,
    /// Local Android address restoration works even without an account relay.
    pub restore_assistant: bool,
    /// Opt into local role grants and classification using the existing daemon status directory.
    #[cfg(target_os = "linux")]
    pub assistant_runtime: Option<std::path::PathBuf>,
    /// Only the device host supplies a checkout for the local CarrotAssist worker.
    #[cfg(target_os = "linux")]
    pub assistant_device: Option<std::path::PathBuf>,
    /// Enable the command ledger and the backup directory.
    #[cfg(target_os = "linux")]
    pub assistant_media: Option<std::path::PathBuf>,
    pub network: Option<NetworkSource>,
    #[cfg(target_os = "linux")]
    pub bluetooth: Option<Bluetooth>,
    /// Only hosts providing an explicit PTY program may attach a terminal.
    #[cfg(target_os = "linux")]
    pub terminal: Option<Terminal>,
    /// Opens support sessions of that terminal to guests outside the network.
    #[cfg(target_os = "linux")]
    pub remote: Option<Remote>,
    #[cfg(target_os = "linux")]
    pub obd: Option<Obd>,
    /// Runs the checkout's own exporter. Needs consent and an ignition that is off.
    #[cfg(target_os = "linux")]
    pub research: Option<Research>,
    #[cfg(target_os = "linux")]
    pub pairing: Option<Pairing>,
    pub guide: Option<carrot_platform::TrainingGuide>,
    /// Only a host with an explicit diagnostic source can reach the local service.
    pub vision: Option<VisionRelay>,
    /// Carrot Vision.
    pub road: Option<RoadHub>,
    /// The driver camera while the car is off.
    pub cabin: Option<RoadHub>,
    pub dashcam: Option<Dashcam>,
    pub recordings: Option<carrot_platform::dashcam::recordings::Recordings>,
    pub delete_recordings: bool,
    #[cfg(target_os = "linux")]
    pub ffmpeg: Option<std::path::PathBuf>,
    /// Explicit host opt-in. A recording catalog alone cannot send data.
    pub uploads: Option<UploadConfig>,
    pub navi: Option<NaviHub>,
    /// The car's readings for other programs.
    pub feeds: Option<FeedHub>,
    pub system: Option<crate::system::SystemSource>,
    pub diagnostics: Option<Diagnostics>,
    /// Independent grant for power requests and the named cleanup roots.
    pub power: Option<Power>,
    /// Serves the recovery page in place of the web, and restarts without the manager.
    pub recovery: Option<Recovery>,
    pub models: Option<carrot_platform::models::ModelFiles>,
    pub write_models: bool,
    /// Without the shared lock path, the checkout is read-only.
    pub repository: Option<std::path::PathBuf>,
    pub repository_lock: Option<std::path::PathBuf>,
}

#[cfg(unix)]
pub fn router_with_sources(
    access: Access,
    jobs: JobStore,
    data_root: Option<std::path::PathBuf>,
    params: SettingsRoot,
    telemetry: crate::telemetry::Telemetry,
    sources: HostSources,
) -> Router {
    router_with_maintenance(access, jobs, data_root, params, telemetry, sources).0
}

/// The host owns scheduling. Constructing a router never starts a git operation.
#[cfg(unix)]
pub use crate::update::{AutoCheck, AutomaticUpdates, RebootSignals};

#[cfg(unix)]
pub fn router_with_maintenance(
    access: Access,
    jobs: JobStore,
    data_root: Option<std::path::PathBuf>,
    params: SettingsRoot,
    telemetry: crate::telemetry::Telemetry,
    sources: HostSources,
) -> (Router, Maintenance) {
    let mut source = SettingsSource::new(Some(params), data_root.clone());
    source.heartbeat = sources.heartbeat.map(std::sync::Arc::new);
    source.assistant = sources.assistant.filter(|_| data_root.is_some());
    #[cfg(target_os = "linux")]
    {
        source.assistant_runtime = sources.assistant_runtime.filter(|_| data_root.is_some());
        source.assistant_commands = sources
            .assistant_media
            .filter(|_| source.assistant_runtime.is_some())
            .map(|media| {
                std::sync::Arc::new(crate::assistant::execution::Commands::new(
                    media,
                    jobs.clone(),
                    sources
                        .assistant_device
                        .filter(|_| crate::assistant::grants::local_origin(&access.origin)),
                ))
            });
    }
    if sources.restore_assistant && crate::assistant::grants::local_origin(&access.origin) {
        source.assistant_grants = data_root.clone();
    }
    let startup = sources.popular_boot_root.zip(data_root.clone());
    let popular_startup = startup.is_some();
    source.popular = sources.popular.map(|config| {
        let mut service = crate::settings::popular::Service::new(config);
        if let Some((system, data)) = startup {
            service = service.with_startup(system, data);
        }
        std::sync::Arc::new(tokio::sync::Mutex::new(service))
    });
    source.network = sources.network;
    #[cfg(target_os = "linux")]
    {
        source.bluetooth = sources.bluetooth;
        source.terminal = sources
            .terminal
            .map(|terminal| TerminalHost::new(terminal, sources.remote));
        source.obd = sources.obd;
        source.research = sources.research.map(std::sync::Arc::new);
        source.pairing = sources.pairing.map(std::sync::Arc::new);
    }
    source.system = sources.system;
    source.diagnostics = sources.diagnostics.map(std::sync::Arc::new);
    source.power = sources.power.map(std::sync::Arc::new);
    source.recovery = sources.recovery.map(std::sync::Arc::new);
    // Recovery can change the next internal model, but never starts the model
    // maintenance worker or exports the GPU report while the device boots.
    if source.recovers() {
        source.recovery_models = sources.models.map(std::sync::Arc::new);
    } else {
        source.models = sources.models.map(std::sync::Arc::new);
    }
    source.write_models = sources.write_models;
    source.write_update_policy = sources.write_update_policy;
    source.updates = sources.repository.map(|root| {
        crate::update::Updates::new(
            root,
            sources.repository_lock.filter(|_| jobs.writable()),
            data_root.clone(),
            sources.check_remote,
            jobs.clone(),
        )
    });
    let automatic = source
        .updates
        .as_ref()
        .filter(|_| source.policy_root(true).is_some())
        .and_then(AutomaticUpdates::new);
    source.guide = sources.guide.map(std::sync::Arc::new);
    source.uploads = sources
        .uploads
        .zip(data_root.clone())
        .filter(|_| sources.write_preferences && jobs.writable())
        .map(|(config, root)| Uploads::new(config, root, jobs.clone(), sources.dashcam.clone()));
    let maintenance = Maintenance {
        source: source.clone(),
        telemetry: telemetry.clone(),
        automatic,
        popular_startup,
    };
    (
        assemble(
            access,
            jobs,
            PreferencesRoot::new(data_root, sources.write_preferences),
            source,
            telemetry,
            VideoSources {
                vision: sources.vision,
                road: sources.road,
                cabin: sources.cabin,
                logs: LogSources {
                    dashcam: sources.dashcam,
                    recordings: sources
                        .recordings
                        .map(|catalog| RecordingLibrary::new(catalog, sources.delete_recordings)),
                    #[cfg(target_os = "linux")]
                    media: sources
                        .ffmpeg
                        .map(|path| std::sync::Arc::new(crate::dashcam::media::Media::new(path))),
                },
                navi: sources.navi,
                feeds: sources.feeds,
            },
        ),
        maintenance,
    )
}

#[derive(Default)]
struct VideoSources {
    vision: Option<VisionRelay>,
    road: Option<RoadHub>,
    cabin: Option<RoadHub>,
    logs: LogSources,
    navi: Option<NaviHub>,
    feeds: Option<FeedHub>,
}

fn assemble(
    access: Access,
    jobs: JobStore,
    preferences: PreferencesRoot,
    source: SettingsSource,
    telemetry: crate::telemetry::Telemetry,
    video: VideoSources,
) -> Router {
    api(access.clone())
        .merge(android::routes(&access))
        .merge(commands::legacy_routes(&access))
        .merge(terminal::legacy_routes(&access))
        .merge(diagnostics::legacy_routes(&access))
        .layer(DefaultBodyLimit::max(4096))
        .merge(vision::routes(&access, video.vision))
        .merge(navi::legacy_routes(&access))
        .merge(feeds::legacy_routes(&access))
        .merge(static_files::routes(&access, source.recovers()))
        .layer(Extension(preferences))
        .layer(Extension(source))
        .layer(Extension(video.road))
        .layer(Extension(Cabin(video.cabin)))
        .layer(Extension(video.logs))
        .layer(Extension(video.navi))
        .layer(Extension(video.feeds))
        .layer(Extension(Streams::new(telemetry)))
        .layer(Extension(jobs))
        .method_not_allowed_fallback(method_not_allowed)
        .fallback(not_found)
        .layer(middleware::from_fn(response_headers))
}
