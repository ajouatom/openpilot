//! Annex B 로 이어진 H.264 를 NAL 하나씩 나눈다.

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NalKind {
    /// 혼자 풀리는 장
    Key,
    Sps,
    Pps,
    /// 장 사이의 표시. mp4 에는 넣지 않는다
    Boundary,
    Other,
}

/// 시작 표시(`00 00 01`) 사이의 것들.
pub fn units(stream: &[u8]) -> impl Iterator<Item = (NalKind, &[u8])> {
    let mut rest = after_start(stream);
    std::iter::from_fn(move || {
        let unit = rest?;
        let end = find_start(unit);
        rest = end.and_then(|end| after_start(&unit[end..]));
        Some(&unit[..end.unwrap_or(unit.len())])
    })
    // 네 바이트짜리 표시의 앞 0 과 끝을 채운 0. NAL 은 0 으로 끝나지 않는다.
    .map(|unit| &unit[..unit.iter().rposition(|byte| *byte != 0).map_or(0, |last| last + 1)])
    .filter(|unit| !unit.is_empty())
    .map(|unit| {
        let kind = match unit[0] & 31 {
            5 => NalKind::Key,
            7 => NalKind::Sps,
            8 => NalKind::Pps,
            9..=12 => NalKind::Boundary,
            _ => NalKind::Other,
        };
        (kind, unit)
    })
}

fn find_start(bytes: &[u8]) -> Option<usize> {
    bytes.windows(3).position(|three| three == [0, 0, 1])
}

fn after_start(bytes: &[u8]) -> Option<&[u8]> {
    find_start(bytes).map(|at| &bytes[at + 3..])
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn splits_on_both_kinds_of_start_codes() {
        let stream =
            [0, 0, 0, 1, 0x67, 1, 2, 0, 0, 1, 0x68, 3, 0, 0, 0, 1, 0x09, 0xF0, 0, 0, 1, 0x65, 0, 4, 0, 0];
        let found: Vec<_> = units(&stream).collect();
        let wanted: [(NalKind, &[u8]); 4] = [
            (NalKind::Sps, &[0x67, 1, 2]),
            (NalKind::Pps, &[0x68, 3]),
            (NalKind::Boundary, &[0x09, 0xF0]),
            (NalKind::Key, &[0x65, 0, 4]),
        ];
        assert_eq!(found, wanted);
        assert_eq!(units(&[]).count() + units(&[1, 2, 3]).count() + units(&[0, 0, 1]).count(), 0);
        assert_eq!(units(&[0, 0, 1, 0x41, 9]).next(), Some((NalKind::Other, &[0x41, 9][..])));
    }
}
