use core::hash::{BuildHasherDefault, Hash, Hasher};
use std::collections::HashMap;

/// 한 장에 모은 그림의 자리.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct Slot {
    pub x: u32,
    pub y: u32,
    pub width: u32,
    pub height: u32,
    /// 그림 원점에서 왼쪽 위 모서리까지
    pub left: i32,
    pub top: i32,
    pub spread: f32,
}

/// 새로 구워 아직 옮기지 않은 그림.
pub(crate) struct Upload<T> {
    pub slot: Slot,
    pub texels: Vec<T>,
}

/// 자리가 없다. 비우고 이번 화면을 처음부터 다시 담아야 한다.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Full;

/// 글자마다 찾으므로 표준 해시보다 가벼운 것을 쓴다. 자리의 이름은 작은 수 몇 개다.
#[derive(Default)]
struct KeyHasher(u64);

impl KeyHasher {
    fn add(&mut self, value: u64) {
        self.0 = (self.0.rotate_left(5) ^ value).wrapping_mul(0x517c_c1b7_2722_0a95);
    }
}

impl Hasher for KeyHasher {
    fn write(&mut self, bytes: &[u8]) {
        bytes.iter().for_each(|byte| self.add(u64::from(*byte)));
    }

    fn write_u8(&mut self, value: u8) {
        self.add(u64::from(value));
    }

    fn write_u16(&mut self, value: u16) {
        self.add(u64::from(value));
    }

    fn write_u32(&mut self, value: u32) {
        self.add(u64::from(value));
    }

    fn write_u64(&mut self, value: u64) {
        self.add(value);
    }

    fn write_isize(&mut self, value: isize) {
        self.add(value as u64);
    }

    /// 곱셈은 위쪽 비트에만 고루 섞이므로 아래쪽으로 옮긴다.
    fn finish(&self) -> u64 {
        self.0 ^ (self.0 >> 32)
    }
}

/// 담은 그림들의 아래쪽 윤곽 한 토막. 이 폭에서는 `y`부터 비어 있다.
#[derive(Clone, Copy)]
struct Edge {
    x: u32,
    y: u32,
    width: u32,
}

/// 작은 그림을 한 장에 모은다. 가장 위로 올릴 수 있는 곳에 채운다.
pub(crate) struct Atlas<K, T> {
    pub width: u32,
    pub height: u32,
    slots: HashMap<K, Slot, BuildHasherDefault<KeyHasher>>,
    /// 왼쪽부터 빈틈없이 이어진 윤곽
    skyline: Vec<Edge>,
    uploads: Vec<Upload<T>>,
    /// 비운 뒤로 자리가 없어 넣지 못한 적이 있는지
    refused: bool,
}

impl<K: Eq + Hash, T> Atlas<K, T> {
    pub fn new(width: u32, height: u32) -> Self {
        let skyline = vec![Edge { x: 0, y: 0, width }];
        Self { width, height, slots: HashMap::default(), skyline, uploads: Vec::new(), refused: false }
    }

    pub fn get(&self, key: &K) -> Option<Slot> {
        self.slots.get(key).copied()
    }

    #[cfg(test)]
    pub fn len(&self) -> usize {
        self.slots.len()
    }

    /// 그림을 넣고 자리를 돌려준다. `slot`의 `x`·`y`는 여기서 정한다.
    pub fn insert(&mut self, key: K, slot: Slot, texels: Vec<T>) -> Result<Slot, Full> {
        debug_assert_eq!(texels.len(), (slot.width * slot.height) as usize);
        let place = if texels.is_empty() { Ok((0, 0)) } else { self.place(slot.width, slot.height) };
        self.refused |= place.is_err();
        let (x, y) = place?;
        let slot = Slot { x, y, ..slot };
        self.slots.insert(key, slot);
        if !texels.is_empty() {
            self.uploads.push(Upload { slot, texels });
        }
        Ok(slot)
    }

    /// 새로 넣은 그림들. 가져가면 비워진다.
    pub fn take_uploads(&mut self) -> std::vec::Drain<'_, Upload<T>> {
        self.uploads.drain(..)
    }

    /// 자리가 모자랐던 판만 비운다.
    pub fn clear_if_refused(&mut self) {
        if self.refused {
            self.slots.clear();
            self.skyline.clear();
            self.skyline.push(Edge { x: 0, y: 0, width: self.width });
            self.uploads.clear();
            self.refused = false;
        }
    }

    fn place(&mut self, width: u32, height: u32) -> Result<(u32, u32), Full> {
        // 번지지 않게 한 칸 띄운다.
        let (w, h) = (width + 1, height + 1);
        let fits = |first: usize| Some((self.top(first, w)?, first)).filter(|(y, _)| y + h <= self.height);
        let (y, first) = (0..self.skyline.len()).filter_map(fits).min().ok_or(Full)?;
        let x = self.skyline[first].x;
        let end = x + w;
        let last = first + self.skyline[first..].partition_point(|edge| edge.x < end) - 1;
        let Edge { x: tail, y: tail_y, width: tail_width } = self.skyline[last];
        let rest = Edge { x: end, y: tail_y, width: tail + tail_width - end };
        let new = Edge { x, y: y + h, width: w };
        self.skyline.splice(first..=last, [new, rest]);
        self.skyline.dedup_by(|next, edge| {
            let joined = next.width == 0 || next.y == edge.y;
            edge.width += if joined { next.width } else { 0 };
            joined
        });
        Ok((x, y))
    }

    /// `first`번째 토막의 왼쪽 끝에 놓을 때의 높이. 오른쪽으로 넘치면 없다.
    fn top(&self, first: usize, width: u32) -> Option<u32> {
        let end = self.skyline[first].x + width;
        let under = self.skyline[first..].iter().take_while(|edge| edge.x < end);
        (end <= self.width).then(|| under.map(|edge| edge.y).max().unwrap_or(0))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn slot(width: u32, height: u32) -> Slot {
        Slot { width, height, ..Slot::default() }
    }

    #[test]
    fn slots_never_overlap() {
        let mut atlas = Atlas::<u32, u8>::new(64, 64);
        let mut taken: Vec<Slot> = Vec::new();
        for key in 0.. {
            let (w, h) = (3 + key % 7, 4 + key % 5);
            let Ok(at) = atlas.insert(key, slot(w, h), vec![0; (w * h) as usize]) else { break };
            assert!(at.x + w <= 64 && at.y + h <= 64);
            for other in &taken {
                let apart = at.x >= other.x + other.width
                    || other.x >= at.x + at.width
                    || at.y >= other.y + other.height
                    || other.y >= at.y + at.height;
                assert!(apart);
            }
            taken.push(at);
        }
        // 크기가 섞여도 판의 대부분을 쓴다.
        let used: u32 = taken.iter().map(|at| (at.width + 1) * (at.height + 1)).sum();
        assert!(used > 64 * 64 * 8 / 10, "{used}");
    }

    #[test]
    fn full_atlas_works_again_after_clearing() {
        let mut atlas = Atlas::<u32, u8>::new(16, 16);
        assert!(atlas.insert(0, slot(15, 15), vec![0; 225]).is_ok());
        assert_eq!(atlas.insert(1, slot(4, 4), vec![0; 16]), Err(Full));
        atlas.clear_if_refused();
        assert!(atlas.insert(1, slot(4, 4), vec![0; 16]).is_ok());
        assert!(atlas.get(&0).is_none());
        atlas.clear_if_refused();
        assert!(atlas.get(&1).is_some());
    }
}
