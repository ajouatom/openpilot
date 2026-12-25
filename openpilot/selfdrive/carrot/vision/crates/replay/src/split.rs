//! 아무 데서나 잘린 기록 조각을 이벤트 하나씩으로 이어 붙인다.

/// 이보다 크거나 조각이 많은 이벤트는 없다. 깨진 기록이다.
const MOST_BYTES: usize = 16 * 1024 * 1024;
const MOST_SEGMENTS: usize = 512;

/// 기록이 깨졌다.
#[derive(Debug, PartialEq, Eq)]
pub struct Broken;

/// 아직 끝나지 않은 이벤트의 앞부분만 들고 있는다.
#[derive(Default)]
pub struct Split {
    rest: Vec<u8>,
}

impl Split {
    pub fn push(&mut self, bytes: &[u8], mut each: impl FnMut(&[u8])) -> Result<(), Broken> {
        self.rest.extend_from_slice(bytes);
        let mut at = 0;
        while let Some(len) = length(&self.rest[at..])? {
            let Some(event) = self.rest.get(at..at + len) else { break };
            each(event);
            at += len;
        }
        self.rest.drain(..at);
        Ok(())
    }
}

/// 이벤트 하나의 길이. 머리가 아직 다 오지 않았으면 없다.
/// 머리는 `[u32 조각 수 - 1][u32 조각의 8바이트 단위 길이]...`이고 8바이트에 맞춘다.
fn length(bytes: &[u8]) -> Result<Option<usize>, Broken> {
    let word = |i: usize| bytes.get(i * 4..i * 4 + 4)?.try_into().ok().map(u32::from_le_bytes);
    let Some(count) = word(0).map(|last| last as usize) else { return Ok(None) };
    if count >= MOST_SEGMENTS {
        return Err(Broken);
    }
    let count = count + 1;
    let mut len = (count + 1).div_ceil(2) * 8;
    for i in 1..=count {
        let Some(words) = word(i) else { return Ok(None) };
        len = len.saturating_add((words as usize).saturating_mul(8));
    }
    if len > MOST_BYTES { Err(Broken) } else { Ok(Some(len)) }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 조각마다 `words`개의 8바이트를 담은 이벤트.
    fn event(segments: &[u32], fill: u8) -> Vec<u8> {
        let mut out = (segments.len() as u32 - 1).to_le_bytes().to_vec();
        segments.iter().for_each(|words| out.extend(words.to_le_bytes()));
        out.resize(out.len().next_multiple_of(8), 0);
        out.resize(out.len() + segments.iter().sum::<u32>() as usize * 8, fill);
        out
    }

    #[test]
    fn events_come_out_whole_wherever_the_pieces_are_cut() {
        let events = [event(&[3], 1), event(&[0, 2], 2), event(&[1, 1, 1], 3)];
        let log = events.concat();
        for size in 1..log.len() {
            let (mut split, mut found) = (Split::default(), Vec::new());
            for piece in log.chunks(size) {
                split.push(piece, |event| found.push(event.to_vec())).unwrap();
            }
            assert_eq!(found, events, "{size}");
        }
    }

    #[test]
    fn a_broken_head_stops_reading() {
        assert_eq!(Split::default().push(&[0xff; 64], |_| ()), Err(Broken));
        assert_eq!(Split::default().push(&event(&[1], 0)[..4], |_| ()), Ok(()));
        let huge = [0u32.to_le_bytes(), u32::MAX.to_le_bytes()].concat();
        assert_eq!(Split::default().push(&huge, |_| ()), Err(Broken));
    }
}
