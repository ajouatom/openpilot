//! 모델이 새로 올 때마다 도로 위 선과 앞차의 잔떨림을 줄이고, 앞길에서 커브와 끼어들기를 읽는다.
//! 디자인 시스템의 `core/steady.js`, `core/ahead.js`와 같은 셈이다.
//!
//! 여기 든 선은 모델이 본 장면의 것이다. 깔린 장면에 맞춰 옮긴 선은 되돌아오지 않는다.

mod ahead;
mod bend;
mod floor;
mod lead;
mod line;

use ahead::{Bends, Merge};
use bend::Correction;
use floor::Floor;
use lead::LeadKeeper;
use line::{Edge, LaneShow, Strand};
use model::{Lead, Road};

use super::Frame;
use super::motion::Step;
use super::road;
use crate::decode::Motion;
use crate::link::seconds_between;
use crate::service::Service as S;

/// 이보다 오래 끊기면 처음부터 다시 본다(초).
const LONGEST: f64 = 0.3;
/// 이보다 오래된 자세는 지금의 기울기가 아니다(초).
const TILT_MAX_AGE: f64 = 0.2;

#[derive(Debug, Default)]
pub(crate) struct Steady {
    /// 마지막 모델의 장면. 없으면 다음 모델부터 새로 본다
    motion: Option<Motion>,
    path: Strand,
    /// 차선이 놓인 바닥에 붙인 길. 이어 보는 것은 `path`다
    floor: Floor,
    correction: Correction,
    lanes: [Strand; 4],
    lane_shows: [LaneShow; 4],
    edges: [Edge; 2],
    edge_stds: [f32; 2],
    bends: Bends,
    merge: Merge,
    lead: LeadKeeper,
}

impl Steady {
    /// 프레임마다 부른다. 레이더만 새로 왔으면 앞차의 자리만 바꾼다.
    pub fn update(&mut self, frame: &Frame) {
        let link = frame.link;
        let new_model = link.updated(S::ModelV2);
        let sound = link.valid(S::ModelV2);
        if frame.session.restarted || (new_model && !sound) {
            *self = Self::default();
        }
        let seconds = if new_model && sound { self.advance(frame) } else { 0.0 };
        if new_model || link.updated(S::RadarState) {
            let radar = road::radar_lead(frame, &frame.msg.radar.lead_one);
            // 모델이 없으면 길도 없어 앞차만 이어 두지 않는다.
            let hold = self.motion.is_some();
            let seen = frame.msg.model.leads[0];
            self.lead.follow(radar, seen, self.path.line(), link.now_ns(), seconds, hold);
        }
    }

    /// 새 모델을 앞의 것에 이어 넣고 그사이의 시간(초)을 준다. 이어지지 않으면 처음부터 보고 0 을 준다.
    fn advance(&mut self, frame: &Frame) -> f32 {
        let model = &frame.msg.model;
        let step = self.motion.zip(model.motion);
        let step = step.and_then(|(before, now)| step_between(&before, &now, tilt(frame)));
        let step = step.as_ref();
        self.motion = model.motion;
        if step.is_none() {
            self.bends = Bends::default();
            self.correction = Correction::default();
            self.merge = Merge::default();
            self.lead = LeadKeeper::default();
        }
        let mut seen = road::seen(frame);
        self.correction.follow(&model.path, &seen.lanes, model.motion.as_ref());
        seen.lanes.iter_mut().chain(&mut seen.edges).for_each(|line| self.correction.apply(line));
        floor::to_paint(&mut seen.lanes);
        self.path.follow(&seen.path, step, true);
        for (strand, line) in self.lanes.iter_mut().zip(&seen.lanes) {
            strand.follow(line, step, false);
        }
        for (show, probability) in self.lane_shows.iter_mut().zip(seen.lane_probs) {
            show.follow(probability, step);
        }
        self.lay(&seen.lane_probs, step.map_or(0.0, |step| step.seconds), frame.msg.calibration.height);
        for ((edge, line), std) in self.edges.iter_mut().zip(&seen.edges).zip(seen.edge_stds) {
            edge.follow(line, std, step);
        }
        self.edge_stds = seen.edge_stds;
        if let Some(step) = step {
            self.bends.advance(step.ahead());
        }
        self.bends.learn(&model.leans);
        let seconds = step.map_or(0.0, |step| step.seconds);
        self.merge.follow(ahead::cut_in(frame), seconds);
        seconds
    }

    /// 놓친 차선은 바로 믿지 않고, 다시 보인 차선은 천천히 믿는다.
    fn lay(&mut self, seen: &[f32; 4], seconds: f32, height: Option<f32>) {
        let sure = [1, 2].map(|i| seen[i].min(self.lane_shows[i].probability));
        let lanes = [self.lanes[1].line(), self.lanes[2].line()];
        self.floor.follow(self.path.line(), lanes, sure, seconds, height);
    }

    /// 다듬은 도로. `moved`는 모델이 본 장면보다 더 나아간 거리(m)다.
    pub fn fill(&self, out: &mut Road, moved: f32) {
        out.path.clone_from(self.floor.line());
        for (into, strand) in out.lanes.iter_mut().zip(&self.lanes) {
            into.clone_from(strand.line());
        }
        for (into, edge) in out.edges.iter_mut().zip(&self.edges) {
            into.clone_from(edge.line());
        }
        out.lane_probs = self.lane_shows.map(|lane| lane.probability);
        out.lane_show = self.lane_shows.map(|lane| lane.show);
        out.edge_stds = self.edge_stds;
        out.edge_show = self.edges.each_ref().map(Edge::show);
        self.bends.fill(&mut out.curve, moved);
        out.cut_in = self.merge.shown();
    }

    pub fn lead(&self) -> Option<Lead> {
        self.lead.shown()
    }
}

/// 속도와 좌우 돌기는 앞 모델의 것, 앞뒤와 좌우로 기운 것은 자세 센서의 것이 가장 잘 맞았다.
/// 기운 것을 빼먹으면 요철에서 선이 영상과 따로 논다.
fn step_between(before: &Motion, now: &Motion, tilt: Option<[f32; 2]>) -> Option<Step> {
    let seconds = seconds_between(now.seen_ns, before.seen_ns);
    if seconds <= 0.0 || seconds > LONGEST {
        return None;
    }
    let [roll, pitch, yaw] = before.turning;
    let [roll, pitch] = tilt.unwrap_or([roll, pitch]);
    Some(Step::over(before.velocity, [roll, pitch, yaw], seconds as f32))
}

/// 가진 자세의 평균. 하나보다 두 개 평균이 정확했다. 없거나 오래되었으면 없다.
fn tilt(frame: &Frame) -> Option<[f32; 2]> {
    let (tilts, link) = (&frame.msg.pose.tilts, frame.link);
    let trusted = link.valid(S::LivePose)
        && frame.this_drive(S::LivePose)
        && link.received_age(S::LivePose) <= TILT_MAX_AGE;
    if !trusted || tilts.is_empty() {
        return None;
    }
    let mean = |axis: usize| tilts.iter().map(|tilt| tilt[axis]).sum::<f32>() / tilts.len() as f32;
    Some([mean(0), mean(1)])
}
