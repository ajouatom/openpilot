use capnp::message::ReaderOptions;
use capnp::serialize::read_message_from_flat_slice;
use model::Settings;

use super::Params;
use crate::car_capnp::car_params;
use crate::decode::finite;

/// 파일이 아직 없으면 `common/params_keys.h`의 기본값을 쓴다.
pub(super) fn read(params: &Params) -> Settings {
    let int = |key, default| params.int(key).unwrap_or(default);
    Settings {
        metric: params.read("IsMetric").is_none_or(|value| value == b"1"),
        show_device_state: int("ShowDeviceState", 1),
        show_date_time: int("ShowDateTime", 1),
        show_tpms: int("ShowTpms", 1),
        show_radar_info: int("ShowRadarInfo", 1),
        show_model_view: int("ShowModelView", 0).clamp(0, 3),
        show_debug_ui: int("ShowDebugUI", 0) > 0,
        show_tire_trajectory: int("CarrotTireTrajectory", 0) > 0,
        obd_paired: params.read("ObdBleAddress").is_some_and(|address| !address.is_empty()),
        share_data: params.flag("ShareData"),
    }
}

/// `carrot/signal_mode.py` `read_mode`
pub(super) fn signal_assist(params: &Params) -> bool {
    matches!(params.int("SignalAssistMode"), Some(1 | 2))
}

/// 지난 주행에서 저장한 차의 최대 횡가속도.
pub(super) fn saved_max_lateral_accel(params: &Params) -> Option<f32> {
    let bytes = params.read("CarParamsPersistent")?;
    let message = read_message_from_flat_slice(&mut bytes.as_slice(), ReaderOptions::new()).ok()?;
    let limit = message.get_root::<car_params::Reader>().ok()?.get_max_lateral_accel();
    finite(limit).filter(|limit| *limit > 0.0)
}
