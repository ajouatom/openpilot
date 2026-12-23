use std::collections::HashMap;
use std::hash::Hash;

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

struct Shelf {
    y: u32,
    height: u32,
    end: u32,
}

/// 작은 그림을 한 장에 모은다. 높이가 비슷한 것끼리 한 줄에 둔다.
pub(crate) struct Atlas<K, T> {
    pub width: u32,
    pub height: u32,
    slots: HashMap<K, Slot>,
    shelves: Vec<Shelf>,
    uploads: Vec<Upload<T>>,
    /// 비운 뒤로 자리가 없어 넣지 못한 적이 있는지
    refused: bool,
}

impl<K: Eq + Hash, T> Atlas<K, T> {
    pub fn new(width: u32, height: u32) -> Self {
        let (slots, shelves, uploads) = (HashMap::new(), Vec::new(), Vec::new());
        Self { width, height, slots, shelves, uploads, refused: false }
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
            self.shelves.clear();
            self.uploads.clear();
            self.refused = false;
        }
    }

    fn place(&mut self, width: u32, height: u32) -> Result<(u32, u32), Full> {
        // 번지지 않게 한 칸 띄운다.
        let (w, h) = (width + 1, height + 1);
        if w > self.width {
            return Err(Full);
        }
        let fits = |shelf: &&mut Shelf| {
            shelf.end + w <= self.width && h <= shelf.height && h * 4 >= shelf.height * 3
        };
        if let Some(shelf) = self.shelves.iter_mut().filter(fits).min_by_key(|shelf| shelf.height) {
            let x = shelf.end;
            shelf.end += w;
            return Ok((x, shelf.y));
        }
        let y = self.shelves.last().map_or(0, |shelf| shelf.y + shelf.height);
        if y + h <= self.height {
            self.shelves.push(Shelf { y, height: h, end: w });
            return Ok((0, y));
        }
        // 새 줄을 낼 수 없으면 높이가 남는 줄이라도 쓴다.
        let loose = self.shelves.iter_mut().filter(|s| s.end + w <= self.width && h <= s.height);
        let shelf = loose.min_by_key(|shelf| shelf.height).ok_or(Full)?;
        let x = shelf.end;
        shelf.end += w;
        Ok((x, shelf.y))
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
        assert!(taken.len() > 40);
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
