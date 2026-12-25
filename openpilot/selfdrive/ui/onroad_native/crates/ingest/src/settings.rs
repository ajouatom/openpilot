//! 사용자가 고른 표시 설정. 기기에서는 설정 파일에서, 기록에서는 그때 적어 둔 설정에서 읽는다.

use capnp::message::ReaderOptions;
use capnp::serialize::read_message_from_flat_slice;
use model::Settings;

use crate::car_capnp::car_params;
use crate::decode::finite;

/// 이름으로 찾는 설정.
pub(crate) trait Lookup {
    /// 값이 있으면 `see`로 본다.
    fn look<T>(&self, key: &str, see: impl FnOnce(&[u8]) -> T) -> Option<T>;
}

pub(crate) fn int(params: &impl Lookup, key: &str) -> Option<i32> {
    params.look(key, |value| str::from_utf8(value).ok()?.trim().parse().ok())?
}

pub(crate) fn flag(params: &impl Lookup, key: &str) -> bool {
    params.look(key, |value| value == b"1").unwrap_or(false)
}

/// 값이 아직 없으면 `common/params_keys.h`의 기본값을 쓴다.
pub(crate) fn read(params: &impl Lookup) -> Settings {
    let int = |key, default| int(params, key).unwrap_or(default);
    Settings {
        metric: params.look("IsMetric", |value| value == b"1").unwrap_or(true),
        show_device_state: int("ShowDeviceState", 1),
        show_date_time: int("ShowDateTime", 1),
        show_tpms: int("ShowTpms", 1),
        show_radar_info: int("ShowRadarInfo", 1),
        show_model_view: int("ShowModelView", 0).clamp(0, 3),
        show_debug_ui: int("ShowDebugUI", 0) > 0,
        show_plot_mode: int("ShowPlotMode", 0),
        show_tire_trajectory: int("CarrotTireTrajectory", 0) > 0,
        obd_paired: params.look("ObdBleAddress", |address| !address.is_empty()).unwrap_or(false),
        share_data: flag(params, "ShareData"),
    }
}

/// `carrot/signal_mode.py` `read_mode`
#[cfg(unix)]
pub(crate) fn signal_assist(params: &impl Lookup) -> bool {
    matches!(int(params, "SignalAssistMode"), Some(1 | 2))
}

/// 지난 주행에서 저장한 차의 최대 횡가속도.
pub(crate) fn saved_max_lateral_accel(params: &impl Lookup) -> Option<f32> {
    let limit = params.look("CarParamsPersistent", |mut bytes| {
        let message = read_message_from_flat_slice(&mut bytes, ReaderOptions::new()).ok()?;
        Some(message.get_root::<car_params::Reader>().ok()?.get_max_lateral_accel())
    })??;
    finite(limit).filter(|limit| *limit > 0.0)
}
