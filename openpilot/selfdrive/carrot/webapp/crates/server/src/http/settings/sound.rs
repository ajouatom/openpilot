use super::*;
use crate::http::ApiPath;
#[cfg(unix)]
use carrot_platform::{ReadError, sound};
#[cfg(unix)]
use carrot_protocol::sound::SoundClip;
#[cfg(any(unix, feature = "openapi"))]
use carrot_protocol::sound::SoundConfig;

pub(in crate::http) const SOUND_CONFIG: &str = "/api/v1/drive/sound";
pub(in crate::http) const SOUND_ASSET: &str = "/api/v1/drive/sound/{asset}";

#[cfg(unix)]
fn sound_config(params: &Params, tizi: bool) -> SoundConfig {
    let language = params
        .setting_text("SoundLanguageSetting")
        .ok()
        .filter(|s| !s.trim().eq_ignore_ascii_case("auto"))
        .or_else(|| {
            params
                .setting_with_version("LanguageSetting")
                .ok()
                .map(|(value, _)| value)
        })
        .unwrap_or_default();
    let pack = sound::pack(&language);
    let volume = |key| match params.setting_int(key) {
        Ok(percent) => percent.clamp(0, 200) as f64 / 100.0,
        // Native Params::getInt returns 0 for a missing key.
        Err(ReadError::MissingKey) => 0.0,
        Err(_) => 1.0,
    };
    SoundConfig {
        volume: volume("SoundVolumeAdjust"),
        engage_volume: volume("SoundVolumeAdjustEngage"),
        clips: sound::alerts(tizi)
            .map(|(alert, file)| SoundClip {
                alert,
                asset: format!("{pack}.{file}"),
                once: matches!(alert, 1 | 2 | 3 | 6 | 23 | 35 | 37),
                engage_volume: matches!(alert, 1 | 2 | 23),
            })
            .collect(),
    }
}

#[cfg(unix)]
impl SettingsSource {
    fn sound_root(&self) -> Result<&(PathBuf, bool), ErrorCode> {
        self.root
            .as_ref()
            .and_then(|root| root.sound.as_ref())
            .ok_or(ErrorCode::Unavailable)
    }
}

#[cfg_attr(feature = "openapi", utoipa::path(get, path = SOUND_CONFIG, responses(
    (status = 200, description = "Device levels and browser playback manifest", body = SoundConfig),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(in crate::http) async fn read_sound_config(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
) -> Response {
    #[cfg(unix)]
    return execute(id, move || {
        let (_, tizi) = source.sound_root()?;
        Ok(sound_config(&source.params()?, *tizi))
    })
    .await;
    #[cfg(not(unix))]
    unsupported(id, source)
}

#[cfg(any(unix, feature = "openapi"))]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[cfg_attr(feature = "openapi", schema(value_type = String, format = Binary))]
struct Wav(Vec<u8>);

#[cfg(any(unix, feature = "openapi"))]
impl IntoResponse for Wav {
    fn into_response(self) -> Response {
        ([(axum::http::header::CONTENT_TYPE, "audio/wav")], self.0).into_response()
    }
}

#[cfg_attr(feature = "openapi", utoipa::path(get, path = SOUND_ASSET,
    params(("asset" = String, Path, description = "Asset id from the playback manifest")), responses(
    (status = 200, description = "One WAV clip up to 1 MiB", body = inline(Wav), content_type = "audio/wav"),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(in crate::http) async fn read_sound_asset(
    ApiPath(id, asset): ApiPath,
    Extension(source): Extension<SettingsSource>,
) -> Response {
    #[cfg(unix)]
    {
        // A browser may preload the whole pack at once. Queue asynchronously
        // and hold the permit through the read even if the client disconnects.
        static READS: tokio::sync::Semaphore = tokio::sync::Semaphore::const_new(4);
        let Ok(permit) = READS.acquire().await else {
            return request_error(id, ErrorCode::Unavailable);
        };
        let result = tokio::task::spawn_blocking(move || {
            let _permit = permit;
            let (root, tizi) = source.sound_root()?;
            sound::read(root, *tizi, &asset).map_err(|error| match error {
                ReadError::MissingFile | ReadError::InvalidPath => ErrorCode::NotFound,
                _ => ErrorCode::Unavailable,
            })
        })
        .await
        .unwrap_or(Err(ErrorCode::Unavailable));
        match result {
            Ok(bytes) => Wav(bytes).into_response(),
            Err(code) => request_error(id, code),
        }
    }
    #[cfg(not(unix))]
    unsupported(id, (source, asset))
}

#[cfg(all(test, unix))]
mod tests {
    use super::*;
    use std::fs;

    #[test]
    fn manifest_tracks_params_device_and_playback_modes() {
        let prefix = format!("carrot-sound-{:016x}", getrandom::u64().unwrap());
        let root = std::env::temp_dir().join(&prefix);
        fs::create_dir(&root).unwrap();
        let params = Params::open(&std::env::temp_dir(), &prefix).unwrap();
        let config = sound_config(&params, false);
        assert_eq!(config.clips[0].asset, "sounds_eng.engage.wav");
        assert_eq!(config.volume, 0.0);

        fs::write(root.join("LanguageSetting"), "main_ko-KR").unwrap();
        fs::write(root.join("SoundLanguageSetting"), " Auto ").unwrap();
        fs::write(root.join("SoundVolumeAdjust"), "250").unwrap();
        fs::write(root.join("SoundVolumeAdjustEngage"), "15").unwrap();
        let config = sound_config(&params, true);
        assert_eq!((config.volume, config.engage_volume), (2.0, 0.15));
        assert_eq!(config.clips[0].asset, "sounds.engage_tizi.wav");
        assert_eq!(config.clips[1].asset, "sounds.disengage_tizi.wav");
        assert_eq!(config.clips[5].asset, config.clips[6].asset);
        assert!(config.clips[5].once && !config.clips[6].once);
        assert!(config.clips[22].once && config.clips[22].engage_volume);

        fs::write(root.join("SoundLanguageSetting"), "zh_Hans").unwrap();
        fs::write(root.join("SoundVolumeAdjust"), "-1").unwrap();
        fs::write(root.join("SoundVolumeAdjustEngage"), "bad").unwrap();
        let config = sound_config(&params, false);
        assert_eq!(config.clips[32].asset, "sounds_chs.audio_10.wav");
        assert_eq!((config.volume, config.engage_volume), (0.0, 1.0));
        fs::remove_dir_all(root).unwrap();
    }
}
