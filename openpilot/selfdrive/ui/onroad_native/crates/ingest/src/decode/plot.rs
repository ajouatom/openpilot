//! 디버그 그래프에 그릴 세 값. 고른 그래프에 드는 칸만 읽는다. `onroad/hud_renderer.py` `PlotRenderer`

use capnp::primitive_list;

use super::{DecodeError, finite};
use crate::log_capnp::{controls_state::lateral_control_state, event};
use crate::service::Service as S;

/// 설정 `ShowPlotMode`의 그래프마다 세 줄이 오는 서비스. 모르는 번호는 끈 것으로 친다.
const fn sources(mode: i32) -> Option<[S; 3]> {
    Some(match mode {
        1 => [S::CarState, S::LongitudinalPlan, S::CarControl],
        2 => [S::LongitudinalPlan, S::CarState, S::CarState],
        3 => [S::ModelV2; 3],
        4 => [S::LongitudinalPlan, S::RadarState, S::RadarState],
        5 => [S::CarState, S::RadarState, S::RadarState],
        6 => [S::ControlsState; 3],
        7 => [S::CarState, S::CarControl, S::LiveParameters],
        8 => [S::CarControl; 3],
        _ => return None,
    })
}

/// 모델이 내다보는 마지막 점. 10초 뒤다
const HORIZON: u32 = 32;

#[derive(Debug, Default)]
pub(crate) struct Plot {
    mode: i32,
    values: [Option<f32>; 3],
}

impl Plot {
    pub fn mode(&self) -> i32 {
        self.mode
    }

    /// 그래프를 바꾸면 앞 그래프의 값을 버린다.
    pub fn choose(&mut self, mode: i32) {
        if self.mode != mode {
            *self = Self { mode, ..Self::default() };
        }
    }

    /// 줄마다 그 값이 온 서비스와 마지막 값. 그래프를 껐으면 없다.
    pub fn lines(&self) -> Option<[(S, Option<f32>); 3]> {
        let sources = sources(self.mode)?;
        Some(core::array::from_fn(|i| (sources[i], self.values[i])))
    }

    pub fn read(&mut self, service: S, event: event::Reader) -> Result<(), DecodeError> {
        use event::Which as E;
        if !sources(self.mode).is_some_and(|sources| sources.contains(&service)) {
            return Ok(());
        }
        let (mode, [first, second, third]) = (self.mode, &mut self.values);
        match event.which()? {
            E::CarState(m) => {
                let m = m?;
                match mode {
                    2 => (*second, *third) = (finite(m.get_v_ego()), finite(m.get_a_ego())),
                    7 => *first = finite(m.get_steering_angle_deg()),
                    _ => *first = finite(m.get_a_ego()),
                }
            }
            E::CarControl(m) => {
                let actuators = m?.get_actuators()?;
                match mode {
                    1 => *third = finite(actuators.get_accel()),
                    7 => *second = finite(actuators.get_steering_angle_deg()),
                    // 기존 그래프는 같은 값을 세 번 겹쳐 그린다. 여기서는 한 줄이면 된다.
                    _ => *first = finite(actuators.get_curvature() * 10_000.0),
                }
            }
            E::LongitudinalPlan(m) => {
                let m = m?;
                match mode {
                    1 => *second = at(m.get_accels()?, 0),
                    2 => *first = at(m.get_speeds()?, 0),
                    _ => *first = at(m.get_accels()?, 0),
                }
            }
            E::ModelV2(m) => {
                let m = m?;
                let (position, velocity) = (m.get_position()?.get_x()?, m.get_velocity()?.get_x()?);
                self.values = [at(position, HORIZON), at(velocity, HORIZON), at(velocity, 0)];
            }
            E::RadarState(m) => {
                let lead = m?.get_lead_one()?;
                let found = |value: f32| finite(value).filter(|_| lead.get_status());
                (*second, *third) = match mode {
                    4 => (found(lead.get_a_lead_k()), found(lead.get_v_rel())),
                    _ => (found(lead.get_a_lead()), found(lead.get_j_lead())),
                };
            }
            E::ControlsState(m) => {
                self.values = match m?.get_lateral_control_state().which()? {
                    lateral_control_state::Which::TorqueState(m) => {
                        let m = m?;
                        [m.get_actual_lateral_accel(), m.get_desired_lateral_accel(), m.get_output()]
                            .map(|value| finite(value * 10.0))
                    }
                    // 토크로 조향하지 않는 차에는 이 값이 없다.
                    _ => [None; 3],
                };
            }
            E::LiveParameters(m) => *third = finite(m?.get_angle_offset_deg() * 10.0),
            _ => {}
        }
        Ok(())
    }
}

fn at(list: primitive_list::Reader<f32>, index: u32) -> Option<f32> {
    if index < list.len() { finite(list.get(index)) } else { None }
}
