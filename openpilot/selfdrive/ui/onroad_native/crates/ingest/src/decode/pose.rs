use arrayvec::ArrayVec;
use capnp::Result;

use super::model::MAX_TURNING;
use crate::log_capnp::live_pose;

/// 이보다 벌어진(ns) 두 값은 이어진 것이 아니다. 보내는 주기는 50 ms 다.
const MAX_GAP: u64 = 150_000_000;

/// 차체가 기우는 빠르기. 마지막 두 개를 들고 있는다.
#[derive(Debug, Default)]
pub(crate) struct Pose {
    /// 구르기 · 숙이기(rad/s). 오래된 것부터
    pub tilts: ArrayVec<[f32; 2], 2>,
    measured_ns: u64,
}

impl Pose {
    /// 깨진 값이면 앞의 것까지 버린다.
    pub fn read(&mut self, m: live_pose::Reader) -> Result<()> {
        let turning = m.get_angular_velocity_device()?;
        let tilt = [turning.get_x(), turning.get_y()];
        let measured_ns = m.get_timestamp();
        let sound = tilt.iter().all(|rate| rate.abs() <= MAX_TURNING);
        if !sound || measured_ns.abs_diff(self.measured_ns) > MAX_GAP {
            self.tilts.clear();
        }
        self.measured_ns = measured_ns;
        if sound {
            if self.tilts.is_full() {
                self.tilts.remove(0);
            }
            self.tilts.push(tilt);
        }
        Ok(())
    }
}
