//! 서비스마다 마지막으로 언제 받았는지. 살아 있음·유효함의 규칙은 `messaging.SubMaster`와 같다.

use crate::service::{Service, ServiceSet};

const COUNT: usize = Service::ALL.len();
const SECOND: u64 = 1_000_000_000;

#[derive(Clone, Copy, Debug)]
struct Link {
    /// 받은 화면 프레임 번호. 받은 적이 없으면 0
    frame: u64,
    received_ns: u64,
    logged_ns: u64,
    valid: bool,
    alive: bool,
}

#[derive(Debug)]
pub(crate) struct Links {
    rows: [Link; COUNT],
    /// 모으는 중인 프레임. 첫 프레임이 1 이라 0 은 받은 적 없음을 뜻한다
    frame: u64,
    now_ns: u64,
    /// 이번 프레임에 새로 왔거나 살아 있음이 바뀐 서비스
    changed: ServiceSet,
}

impl Links {
    pub fn new() -> Self {
        let rows = core::array::from_fn(|i| {
            let on_demand = Service::ALL[i].hz() == 0.0;
            Link { frame: 0, received_ns: 0, logged_ns: 0, valid: on_demand, alive: on_demand }
        });
        Self { rows, frame: 1, now_ns: 0, changed: ServiceSet::default() }
    }

    pub fn receive(&mut self, service: Service, logged_ns: u64, valid: bool, received_ns: u64) {
        let row = &mut self.rows[service as usize];
        *row = Link { frame: self.frame, received_ns, logged_ns, valid, alive: row.alive };
        self.changed.insert(service);
    }

    /// 프레임을 셈하기 직전. 소식이 열 주기 넘게 없으면 끊긴 것으로 본다.
    pub fn check(&mut self, now_ns: u64) {
        self.now_ns = now_ns;
        for &service in Service::ALL {
            if service.hz() == 0.0 {
                continue;
            }
            let row = &mut self.rows[service as usize];
            let age = now_ns.saturating_sub(row.received_ns) as f64 / SECOND as f64;
            let alive = row.frame > 0 && age < 10.0 / service.hz() as f64;
            if alive != row.alive {
                row.alive = alive;
                self.changed.insert(service);
            }
        }
    }

    /// 프레임을 다 셈한 뒤.
    pub fn finish_frame(&mut self) {
        self.changed = ServiceSet::default();
        self.frame += 1;
    }

    pub const fn now_ns(&self) -> u64 {
        self.now_ns
    }

    pub const fn frame(&self) -> u64 {
        self.frame
    }

    pub const fn changed(&self) -> ServiceSet {
        self.changed
    }

    pub fn updated(&self, service: Service) -> bool {
        self.rows[service as usize].frame == self.frame
    }

    pub fn seen(&self, service: Service) -> bool {
        self.rows[service as usize].frame > 0
    }

    pub fn valid(&self, service: Service) -> bool {
        self.rows[service as usize].valid
    }

    pub fn alive(&self, service: Service) -> bool {
        self.rows[service as usize].alive
    }

    /// 유효하고 살아 있다.
    pub fn healthy(&self, service: Service) -> bool {
        let row = &self.rows[service as usize];
        row.valid && row.alive
    }

    /// 그 프레임이나 그 뒤에 받았다.
    pub fn since(&self, service: Service, frame: u64) -> bool {
        let row = &self.rows[service as usize];
        row.frame > 0 && row.frame >= frame
    }

    pub fn after(&self, service: Service, frame: u64) -> bool {
        self.rows[service as usize].frame > frame
    }

    /// 받은 지 얼마나 지났는지(초).
    pub fn received_age(&self, service: Service) -> f64 {
        seconds_between(self.now_ns, self.rows[service as usize].received_ns)
    }

    /// 보낸 지 얼마나 지났는지(초). 시계가 어긋나면 음수일 수 있다.
    pub fn logged_age(&self, service: Service) -> f64 {
        seconds_between(self.now_ns, self.rows[service as usize].logged_ns)
    }
}

pub(crate) fn seconds_between(later: u64, earlier: u64) -> f64 {
    (later as i128 - earlier as i128) as f64 / SECOND as f64
}
