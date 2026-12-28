//! 외부 연산 장치 이름표. `onroad/hud_renderer.py` `_draw_egpu_badge`

use model::{Compute, ComputeState};
use serde_json::Value;

use super::{Params, age, text};

const RECOVERY_MAX_AGE: f64 = 3.0;

pub(super) fn badge(label: impl Into<String>, state: ComputeState) -> Compute {
    Compute { label: label.into(), state }
}

/// 파라미터에 적힌 eGPU 상태.
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct EgpuFlags {
    pub present: bool,
    pub compiled: bool,
    pub loading: bool,
    pub active: bool,
    pub failed: bool,
}

impl EgpuFlags {
    pub fn read(params: &Params) -> Self {
        Self {
            present: params.flag("UsbGpuPresent"),
            compiled: params.flag("UsbGpuCompiled"),
            loading: params.flag("UsbGpuLoading"),
            active: params.flag("UsbGpuActive"),
            failed: params.flag("UsbGpuStartupFailed"),
        }
    }

    fn working(self) -> bool {
        self.active || self.loading || self.failed
    }

    /// `system/hardware/usbgpu.py` `usbgpu_badge_state`
    fn own_badge(self) -> Compute {
        if self.failed {
            badge("eGPU ERROR", ComputeState::Error)
        } else if self.loading {
            badge("eGPU", ComputeState::Loading)
        } else if self.active {
            badge("eGPU", ComputeState::Active)
        } else if !self.compiled {
            badge("eGPU", ComputeState::NotCompiled)
        } else {
            badge("eGPU", ComputeState::Ready)
        }
    }
}

/// 돌고 있는 것이 먼저다. 그다음은 복구 · Jetson · 모델 받기 차례다.
pub(super) fn choose(
    flags: EgpuFlags,
    delivery: Option<Compute>,
    jetlink: Option<Compute>,
    recovery: Option<Compute>,
) -> Option<Compute> {
    if !flags.present && !flags.working() && delivery.is_none() && jetlink.is_none() {
        return None;
    }
    if flags.active {
        return Some(flags.own_badge());
    }
    let delivery = delivery.filter(|_| !flags.working());
    Some(recovery.or(jetlink).or(delivery).unwrap_or_else(|| flags.own_badge()))
}

/// `modeld/big_model_status.py` `delivery_badge`
pub(super) fn delivery(status: &Value) -> Option<Compute> {
    if status.get("schema_version")?.as_i64()? != 1 {
        return None;
    }
    let code = text(status, "error_code");
    Some(match text(status, "state") {
        "waiting_for_network" if code == "clock" => badge("eGPU CLOCK", ComputeState::Loading),
        "waiting_for_network" => badge("eGPU NET", ComputeState::Loading),
        "downloading" | "verifying" | "installing" => badge("eGPU SETUP", ComputeState::Loading),
        "installed" => badge("eGPU NEXT", ComputeState::Ready),
        "error" if code == "rejected" => badge("eGPU FILE", ComputeState::Error),
        "error" => badge("eGPU ERROR", ComputeState::Error),
        _ => return None,
    })
}

/// `common/egpu_recovery_status.py` `read_status` · `recovery_badge`
pub(super) fn recovery(status: &Value, now: f64) -> Option<Compute> {
    if age(status, "updated", now)? >= RECOVERY_MAX_AGE {
        return None;
    }
    Some(match text(status, "state") {
        "waiting" | "recovering" => badge("eGPU RETRY", ComputeState::Loading),
        "ready" => badge("eGPU READY", ComputeState::Ready),
        "stopped" => badge("eGPU ERROR", ComputeState::Error),
        _ => return None,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn nothing_attached_shows_nothing() {
        let retry = recovery(&json!({"updated": 1.0, "state": "waiting"}), 2.0);
        assert!(retry.is_some());
        assert_eq!(choose(EgpuFlags::default(), None, None, retry), None);
    }

    #[test]
    fn a_running_gpu_hides_every_other_label() {
        let flags = EgpuFlags { present: true, active: true, compiled: true, ..EgpuFlags::default() };
        let jetson = Some(badge("jetSON", ComputeState::Active));
        assert_eq!(choose(flags, None, jetson.clone(), None), Some(badge("eGPU", ComputeState::Active)));
        let idle = EgpuFlags { active: false, ..flags };
        assert_eq!(choose(idle, None, jetson.clone(), None), jetson);
        assert_eq!(choose(idle, None, None, None).unwrap().state, ComputeState::Ready);
    }

    #[test]
    fn delivery_waits_behind_a_failure() {
        let setup = delivery(&json!({"schema_version": 1, "state": "downloading"}));
        assert_eq!(setup, Some(badge("eGPU SETUP", ComputeState::Loading)));
        let failed = EgpuFlags { present: true, failed: true, ..EgpuFlags::default() };
        assert_eq!(choose(failed, setup.clone(), None, None).unwrap().label, "eGPU ERROR");
        assert_eq!(choose(EgpuFlags::default(), setup.clone(), None, None), setup);
        assert_eq!(delivery(&json!({"schema_version": 2, "state": "downloading"})), None);
    }
}
