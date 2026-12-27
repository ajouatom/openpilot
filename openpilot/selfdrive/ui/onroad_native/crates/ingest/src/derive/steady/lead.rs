//! 앞차. 잠깐 놓쳐도 이어 두고, 옆 자리를 모르는 레이더에는 카메라가 본 자리를 쓴다.

use model::{Lead, LeadSource, Line};

use super::line::lateral_at;
use crate::decode::SeenLead;
use crate::link::seconds_between;

/// 놓친 앞차를 이어 두는 시간(초). 새로 잡히는 것은 늦추지 않는다.
const HOLD: f64 = 0.4;
/// 앞차까지의 거리는 앞범퍼부터, 모델의 자리는 카메라부터 잰다(m). `carrot/radar` `RADAR_TO_CAMERA`
pub(super) const RADAR_TO_CAMERA: f32 = 1.52;
/// 앞차가 길에서 이보다(m) 벗어났다고 보지 않는다.
const MAX_ASIDE: f32 = 2.5;

#[derive(Debug, Default)]
pub(super) struct LeadKeeper {
    /// 레이더가 준 그대로의 마지막 앞차
    last: Option<Lead>,
    last_ns: u64,
    /// 옆 자리를 모르는 앞차가 길 가운데에서 오른쪽으로 벗어난 양(m)
    aside: Option<f32>,
    shown: Option<Lead>,
}

impl LeadKeeper {
    pub const fn shown(&self) -> Option<Lead> {
        self.shown
    }

    /// `seconds`는 앞 모델에서 여기까지의 시간이다. 레이더만 새로 왔으면 0 이다.
    pub fn follow(
        &mut self,
        radar: Option<Lead>,
        seen: Option<SeenLead>,
        path: &Line,
        now_ns: u64,
        seconds: f32,
        hold: bool,
    ) {
        if let Some(lead) = radar.filter(|lead| lead.distance > 0.0) {
            (self.last, self.last_ns) = (Some(lead), now_ns);
        } else if hold && seconds_between(now_ns, self.last_ns) <= HOLD {
            self.last = self.last.and_then(|lead| coast(lead, seconds));
        } else {
            self.last = None;
        }
        self.shown = self.last.or(radar);
        let unknown = |lead: &Lead| lead.source != LeadSource::Vision && lead.lateral == 0.0;
        let Some(lead) = self.last.filter(unknown) else {
            self.aside = None;
            return;
        };

        // 옆 자리를 늘 0 으로 주는 레이더가 있어 커브에서 박스가 앞차를 벗어난다.
        // 카메라가 같은 거리에서 본 차가 있으면 그 자리를, 없으면 길 위를 쓴다. 길에서 벗어난 양만 다듬는다.
        let center = lateral_at(path, lead.distance + RADAR_TO_CAMERA).unwrap_or(0.0);
        let same = |seen: &SeenLead| {
            let gap = (seen.x - RADAR_TO_CAMERA - lead.distance).abs();
            seen.probability > 0.5 && gap < (lead.distance * 0.25).max(4.0)
        };
        let off = match seen.filter(same) {
            Some(seen) => (seen.y - center).clamp(-MAX_ASIDE, MAX_ASIDE),
            None => self.aside.unwrap_or(0.0),
        };
        let share = if seconds > 0.0 { 0.15 } else { 0.0 };
        let aside = self.aside.map_or(off, |aside| aside + (off - aside) * share);
        self.aside = Some(aside);
        self.shown = Some(Lead { lateral: -(center + aside), ..lead });
    }
}

/// 상대속도로 이어 간 자리. 닿을 만큼 가까워지면 놓는다.
fn coast(lead: Lead, seconds: f32) -> Option<Lead> {
    let distance = lead.distance + lead.relative_speed.unwrap_or(0.0) * seconds;
    (distance > 0.0 && distance.is_finite()).then_some(Lead { distance, ..lead })
}
