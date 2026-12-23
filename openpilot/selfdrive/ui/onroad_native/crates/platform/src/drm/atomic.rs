use std::io;

use super::card::Card;
use super::property::{Prop, Properties};
use super::raw;

/// 한꺼번에 바꿀 plane 속성들. 자리를 다시 쓰므로 프레임마다 메모리를 잡지 않는다.
#[derive(Debug, Default)]
pub struct Request {
    objects: Vec<u32>,
    counts: Vec<u32>,
    properties: Vec<u32>,
    values: Vec<u64>,
}

/// 요청을 어떻게 걸지.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Commit {
    /// 되는지만 묻는다. 화면은 바뀌지 않는다
    Test,
    /// 바로 돌아오고, 화면에 나가면 이 번호로 알린다
    Event(u64),
    /// 끝날 때까지 기다린다
    Wait,
}

impl Request {
    pub fn clear(&mut self) {
        self.objects.clear();
        self.counts.clear();
        self.properties.clear();
        self.values.clear();
    }

    /// 한 plane 에 넣을 값들. 없는 속성은 건너뛰므로 꼭 필요한 것은 먼저 확인한다.
    pub fn plane(&mut self, plane: &Properties, values: impl IntoIterator<Item = (Prop, u64)>) {
        let before = self.properties.len();
        for (prop, value) in values {
            if let Some(id) = plane.id(prop) {
                self.properties.push(id);
                self.values.push(value);
            }
        }
        self.objects.push(plane.plane);
        self.counts.push((self.properties.len() - before) as u32);
    }

    pub fn commit(&mut self, card: &Card, how: Commit) -> io::Result<()> {
        let (flags, user_data) = match how {
            Commit::Test => (raw::ATOMIC_TEST_ONLY, 0),
            Commit::Event(token) => (raw::ATOMIC_NONBLOCK | raw::FLIP_EVENT, token),
            Commit::Wait => (0, 0),
        };
        let mut wanted = raw::Atomic {
            flags,
            object_count: self.objects.len() as u32,
            objects: self.objects.as_ptr() as u64,
            property_counts: self.counts.as_ptr() as u64,
            properties: self.properties.as_ptr() as u64,
            values: self.values.as_ptr() as u64,
            reserved: 0,
            user_data,
        };
        // SAFETY: 네 목록은 적은 개수만큼 길고 커널은 읽기만 한다.
        unsafe { card.call(raw::ATOMIC, &mut wanted) }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn groups_properties_by_plane() {
        let mut request = Request::default();
        for _ in 0..2 {
            request.clear();
            request.plane(&Properties::full(40), [(Prop::Fb, 5), (Prop::Crtc, 6)]);
            request.plane(&Properties::full(41).without(Prop::Zpos), [(Prop::Zpos, 1), (Prop::Fb, 7)]);
        }
        assert_eq!(request.objects, [40, 41]);
        assert_eq!(request.counts, [2, 1]);
        assert_eq!(request.properties, [2, 3, 2]);
        assert_eq!(request.values, [5, 6, 7]);
    }
}
