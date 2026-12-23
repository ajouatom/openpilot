//! DRM fd 에서 읽은 이벤트 묶음.

const VBLANK: u32 = 1;
const FLIP_COMPLETE: u32 = 2;
const HEAD: usize = 8;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Vblank,
    Flip,
}

/// 묶음 안의 이벤트마다 종류와 우리가 붙인 번호를 준다. 모르는 종류는 건너뛴다.
pub fn parse(mut bytes: &[u8]) -> impl Iterator<Item = (Kind, u64)> + '_ {
    core::iter::from_fn(move || {
        loop {
            let kind = word(bytes, 0)?;
            let length = word(bytes, 4)? as usize;
            // 길이가 틀리면 다음 이벤트의 자리를 알 수 없다.
            let event = bytes.get(..length).filter(|_| length >= HEAD)?;
            bytes = &bytes[length..];
            let kind = match kind {
                VBLANK => Kind::Vblank,
                FLIP_COMPLETE => Kind::Flip,
                _ => continue,
            };
            if let Some(token) = event.get(HEAD..HEAD + 8) {
                return Some((kind, u64::from_ne_bytes(token.try_into().ok()?)));
            }
        }
    })
}

fn word(bytes: &[u8], at: usize) -> Option<u32> {
    Some(u32::from_ne_bytes(bytes.get(at..at + 4)?.try_into().ok()?))
}

#[cfg(test)]
pub mod tests {
    use super::*;

    pub fn event(kind: u32, token: u64) -> Vec<u8> {
        let mut bytes = [kind.to_ne_bytes(), 32_u32.to_ne_bytes()].concat();
        bytes.extend(token.to_ne_bytes());
        bytes.resize(32, 0);
        bytes
    }

    #[test]
    fn reads_several_events_and_skips_unknown_ones() {
        let bytes = [event(1, 7), event(0x8000_0000, 9), event(2, 8)].concat();
        assert_eq!(parse(&bytes).collect::<Vec<_>>(), [(Kind::Vblank, 7), (Kind::Flip, 8)]);
    }

    #[test]
    fn broken_bytes_end_the_list() {
        assert_eq!(parse(&[]).count(), 0);
        assert_eq!(parse(&event(2, 8)[..31]).count(), 0);
        assert_eq!(parse(&[2, 0, 0, 0, 0, 0, 0, 0]).count(), 0);
        let short = [2_u32.to_ne_bytes(), 8_u32.to_ne_bytes()].concat();
        assert_eq!(parse(&short).count(), 0);
    }
}
