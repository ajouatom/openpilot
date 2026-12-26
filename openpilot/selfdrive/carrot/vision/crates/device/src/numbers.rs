/// 이보다 오래(1초) 빈 자리는 이어 붙인다.
const LONGEST_GAP: u32 = 20;

/// 보내는 장면의 번호. 카메라의 번호를 따르되, camerad 가 다시 켜지거나 카메라가 바뀌어도 늘 커진다.
/// 받는 쪽은 번호를 20 으로 나눈 것을 영상의 시각으로 쓴다.
#[derive(Debug, Default)]
pub struct Numbers {
    last: Option<u32>,
    /// 카메라가 마지막으로 준 번호와 그것을 바꾼 번호
    seen: Option<(u32, u32)>,
}

impl Numbers {
    /// 카메라 장면 하나.
    pub fn camera(&mut self, id: u32) -> u32 {
        let floor = self.last.map_or(0, |last| last + 1);
        let number = match (self.seen, self.last) {
            (_, None) => id,
            (Some((before, given)), _) if id > before && id - before <= LONGEST_GAP => {
                (given + (id - before)).max(floor)
            }
            _ => floor,
        };
        self.seen = Some((id, number));
        self.last = Some(number);
        number
    }

    /// 카메라 없이 지난 한 장의 시간.
    pub fn tick(&mut self) -> u32 {
        let number = self.last.map_or(0, |last| last + 1);
        self.last = Some(number);
        number
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn numbers_only_grow_and_keep_short_gaps() {
        let mut numbers = Numbers::default();
        let mut camera = |ids: &[u32]| ids.iter().map(|id| numbers.camera(*id)).collect::<Vec<_>>();
        assert_eq!(camera(&[70_000, 70_001, 70_004]), [70_000, 70_001, 70_004]);
        assert_eq!(camera(&[70_004]), [70_005], "광각도 같은 번호를 준다");
        assert_eq!(camera(&[70_100, 70_101]), [70_006, 70_007], "긴 틈");
        assert_eq!(camera(&[3, 4]), [70_008, 70_009], "camerad 가 다시 켜졌다");
        assert_eq!([numbers.tick(), numbers.tick()], [70_010, 70_011]);
        assert_eq!([numbers.camera(5), numbers.camera(6)], [70_012, 70_013]);
    }

    #[test]
    fn a_camera_that_comes_late_goes_on_from_the_clock() {
        let mut numbers = Numbers::default();
        assert_eq!(
            [numbers.tick(), numbers.tick(), numbers.camera(9_000), numbers.camera(9_002)],
            [0, 1, 2, 4]
        );
    }
}
