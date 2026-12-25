//! 기록의 메시지를 흘려 보며 화면 값을 1초에 스무 벌 만든다.
//!
//! 모델 결과가 올 때마다 그 모델이 본 장면의 값으로 한 벌을 만든다. 도로 위 선이 영상과 정확히 맞는다.
//! 모델이 없는 기록(qlog)은 기록 시각을 따라 만든다.

use ingest::rlog::{self, Events};
use ingest::{Service, SnapshotBuilder};
use model::Device;

use crate::clock;

pub const NO_FRAME: u32 = u32::MAX;

const PERIOD_NS: u64 = 50_000_000;
/// 모델이 이만큼 오지 않으면 기록 시각을 따라간다.
const LATE_NS: u64 = 120_000_000;
/// 기록의 처음 이만큼은 모아 두고 본다. 드물게 오는 값도 첫 장부터 있어야 한다.
const HEAD_NS: u64 = 1_000_000_000;
/// 시동을 알리는 deviceState 는 솎아 낸 기록에서 몇 초에 한 번 온다. 이만큼까지 기다린다.
const LONG_HEAD_NS: u64 = 10_000_000_000;
/// 솎아 낸 기록에서 마지막 값을 이만큼 이어 쓴다.
const HOLD_NS: u64 = 1_000_000_000;
/// 한 기록에서 만드는 값의 한계. 기록 하나는 1분이다.
const MOST: usize = 8192;

/// 서비스의 마지막 메시지. 한 벌을 만드는 사이 여럿이 와도 기기처럼 마지막 것만 읽는다.
#[derive(Default)]
struct Kept {
    bytes: Vec<u8>,
    logged_ns: u64,
    fresh: bool,
}

struct Early {
    service: Service,
    logged_ns: u64,
    bytes: Vec<u8>,
}

#[derive(Default)]
pub struct Film {
    /// 값들을 이어 붙인 것
    pub values: Vec<u8>,
    /// 값마다 `values`에서 끝나는 자리
    pub ends: Vec<u32>,
    pub times: Vec<u64>,
    pub frames: Vec<u32>,
    builder: SnapshotBuilder,
    device: Device,
    zone_minutes: i32,
    /// 1970년부터의 시각에서 단조 시계를 뺀 것
    wall_offset_ns: Option<i128>,
    /// 아직 모으는 중인 처음 부분
    head: Vec<Early>,
    playing: bool,
    kept: Vec<Kept>,
    first_ns: u64,
    now_ns: u64,
    last_ns: u64,
    by_model: bool,
    car_states: u32,
}

impl Film {
    pub fn new(zone_minutes: i32) -> Self {
        let kept = Service::ALL.iter().map(|_| Kept::default()).collect();
        Self { zone_minutes, kept, ..Self::default() }
    }

    /// 기록의 이벤트 하나. 읽지 못한 것은 기기에서도 받지 않은 것이 된다.
    pub fn take(&mut self, event: &[u8]) {
        let Some(Ok(event)) = Events::new(event).next() else { return };
        let Some(service) = event.service else {
            if self.wall_offset_ns.is_none() && self.first_ns == 0 {
                self.read_start(event.bytes, event.logged_ns);
            }
            return;
        };
        if self.playing {
            return self.play(service, event.logged_ns, event.bytes);
        }
        if self.head.is_empty() {
            self.first_ns = event.logged_ns;
        }
        self.head.push(Early { service, logged_ns: event.logged_ns, bytes: event.bytes.into() });
        let waited = event.logged_ns.saturating_sub(self.first_ns);
        let knows_ignition = || self.head.iter().any(|early| early.service == Service::DeviceState);
        if waited >= LONG_HEAD_NS || waited >= HEAD_NS && knows_ignition() {
            self.play_head();
        }
    }

    pub fn finish(&mut self) {
        if !self.playing {
            self.play_head();
        }
    }

    fn read_start(&mut self, event: &[u8], logged_ns: u64) {
        let Some(start) = rlog::start(event) else { return };
        self.wall_offset_ns = Some(i128::from(start.wall_ns) - i128::from(logged_ns));
        self.device = start.device;
        let inputs = self.builder.inputs_mut();
        (inputs.device, inputs.files) = (start.device, start.files);
        if clock::local(start.wall_ns, 0).is_none() {
            inputs.files.settings.show_date_time = 0;
        }
    }

    /// 서비스마다 처음 온 값을 기록이 시작할 때부터 있던 것으로 친다.
    fn play_head(&mut self) {
        self.playing = true;
        let head = core::mem::take(&mut self.head);
        (self.now_ns, self.last_ns) = (self.first_ns, self.first_ns);
        for &service in Service::ALL {
            if let Some(first) = head.iter().find(|early| early.service == service) {
                drop(self.builder.apply(service, &first.bytes, self.first_ns));
            }
        }
        self.builder.snapshot(self.first_ns);
        for Early { service, logged_ns, bytes } in head {
            self.play(service, logged_ns, &bytes);
        }
    }

    fn play(&mut self, service: Service, logged_ns: u64, bytes: &[u8]) {
        let kept = &mut self.kept[service as usize];
        kept.bytes.clear();
        kept.bytes.extend_from_slice(bytes);
        (kept.logged_ns, kept.fresh) = (logged_ns, true);
        self.now_ns = self.now_ns.max(logged_ns);
        self.car_states += u32::from(service == Service::CarState);
        let waited = self.now_ns - self.last_ns;
        if service == Service::ModelV2 {
            self.shoot(rlog::seen_frame(bytes));
        } else if waited >= if self.by_model { LATE_NS } else { PERIOD_NS } {
            self.shoot(None);
        }
    }

    /// 지금까지 온 것으로 값 한 벌을 만든다.
    fn shoot(&mut self, frame: Option<u32>) {
        if self.times.len() == MOST {
            return;
        }
        let (now, thinned) = (self.now_ns, self.thinned());
        for (&service, kept) in Service::ALL.iter().zip(&mut self.kept) {
            // 솎아 낸 기록에서는 소식이 뜸해도 끊긴 것이 아니다.
            let held = thinned && kept.logged_ns + HOLD_NS > now && !kept.bytes.is_empty();
            if core::mem::take(&mut kept.fresh) || held {
                drop(self.builder.apply(service, &kept.bytes, now));
            }
        }
        let files = &mut self.builder.inputs_mut().files;
        // 어떤 장치를 골랐는지는 기록에 남지 않지만, 값이 있으면 고른 것이다.
        files.settings.obd_paired |= !self.kept[Service::ObdData as usize].bytes.is_empty();
        let wall_ns = self.wall_offset_ns.and_then(|offset| u64::try_from(offset + i128::from(now)).ok());
        if let Some(clock) = wall_ns.and_then(|wall_ns| clock::local(wall_ns, self.zone_minutes)) {
            files.clock = clock;
        }
        let snapshot = self.builder.snapshot(now);
        if self.kept[Service::DeviceState as usize].bytes.is_empty() {
            // 기록은 시동이 켜져 있을 때만 남는다.
            let mut snapshot = snapshot.clone();
            snapshot.drive.started = true;
            wire::encode(self.device, &snapshot, &mut self.values);
        } else {
            wire::encode(self.device, snapshot, &mut self.values);
        }
        self.ends.push(self.values.len() as u32);
        self.times.push(now);
        self.frames.push(frame.unwrap_or(NO_FRAME));
        (self.last_ns, self.by_model) = (now, frame.is_some());
    }

    /// 100 Hz 로 오는 값이 20 Hz 보다 뜸하면 솎아 낸 기록이다.
    fn thinned(&self) -> bool {
        self.car_states >= 5 && (self.now_ns - self.first_ns) / u64::from(self.car_states) > PERIOD_NS
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// `openpilot/cereal/log.capnp` Event 의 갈래 번호.
    const CAR_STATE: u16 = 21;
    const MODEL: u16 = 73;
    const MS: u64 = 1_000_000;

    /// 첫 칸만 채운 메시지. 나머지는 스키마 기본값으로 읽힌다.
    fn event(which: u16, at_ms: u64, first: u64) -> Vec<u8> {
        let structure = |data: u64, pointers: u64| (data << 32) | (pointers << 48);
        let words = [5 << 32, structure(2, 1), at_ms * MS, which.into(), structure(1, 0), first];
        words.iter().flat_map(|word| word.to_le_bytes()).collect()
    }

    fn run(events: impl IntoIterator<Item = Vec<u8>>) -> Film {
        let mut film = Film::new(0);
        events.into_iter().for_each(|event| film.take(&event));
        film.finish();
        film
    }

    fn snapshots(film: &Film) -> Vec<model::UiSnapshot> {
        let starts = std::iter::once(0).chain(film.ends.iter().map(|end| *end as usize));
        let pieces = starts.zip(&film.ends).map(|(start, end)| &film.values[start..*end as usize]);
        pieces.map(|bytes| wire::decode(bytes).unwrap().1).collect()
    }

    fn lost(film: &Film) -> Vec<bool> {
        snapshots(film).iter().map(|now| now.car.lost).collect()
    }

    #[test]
    fn a_log_that_never_tells_the_ignition_is_still_a_drive() {
        let film = run((1000..3000).step_by(10).map(|at| event(CAR_STATE, at, 0)));
        assert!(snapshots(&film).iter().all(|now| now.drive.started));
    }

    #[test]
    fn every_model_result_gives_the_values_of_its_own_picture() {
        let car = (1000..3000).step_by(10).map(|at| (CAR_STATE, at, 0));
        let model = (1005..3000).step_by(50).map(|at| (MODEL, at, at / 50));
        let mut all: Vec<_> = car.chain(model).collect();
        all.sort_by_key(|(_, at, _)| *at);
        let film = run(all.into_iter().map(|(which, at, first)| event(which, at, first)));
        assert_eq!(film.frames, (20..60).collect::<Vec<u32>>());
        assert_eq!(film.times[..2], [1005 * MS, 1055 * MS]);
    }

    #[test]
    fn a_log_without_a_model_follows_the_clock() {
        let film = run((1000..3000).step_by(10).map(|at| event(CAR_STATE, at, 0)));
        assert!((39..=40).contains(&film.times.len()), "{}", film.times.len());
        assert!(film.frames.iter().all(|frame| *frame == NO_FRAME));
    }

    #[test]
    fn a_thinned_log_does_not_look_like_a_lost_car() {
        let thinned = run((1000..6000).step_by(100).map(|at| event(CAR_STATE, at, 0)));
        assert!(!lost(&thinned)[10..].contains(&true));
        // 차 소식만 끊기고 모델은 계속 온다.
        let stopped = (1000..3000).step_by(10).map(|at| event(CAR_STATE, at, 0));
        let stopped = run(stopped.chain((3000..4000).step_by(50).map(|at| event(MODEL, at, 0))));
        assert_eq!(lost(&stopped).last(), Some(&true));
    }
}
