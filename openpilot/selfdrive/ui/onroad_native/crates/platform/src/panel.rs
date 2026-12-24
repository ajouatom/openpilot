//! 패널이 달린 방향. 패널은 세로로 달려 있고 화면은 가로로 쓴다.

use std::fs;

const SOM_ID: &str = "/sys/devices/platform/vendor/vendor:gpio-som-id/som_id";

/// 가로 화면을 세로 패널에 놓는 방향. `raster::gles::Turn`의 같은 이름과 뜻이 같다.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mount {
    /// 화면의 위쪽이 패널의 오른쪽에 온다. C3·C3X
    Clockwise,
    /// 화면의 위쪽이 패널의 왼쪽에 온다
    Counterclockwise,
}

impl Mount {
    /// 지금 기기의 방향. raylib `rcore_comma.c`의 `canonical_zero`와 같은 규칙이다.
    pub fn detect() -> Self {
        fs::read_to_string(SOM_ID).map_or(Self::Clockwise, |text| Self::from_som_id(&text))
    }

    fn from_som_id(text: &str) -> Self {
        if text.trim() == "1" { Self::Counterclockwise } else { Self::Clockwise }
    }

    /// 패널의 한 점이 화면의 어디인지. `screen`은 화면(가로)의 폭과 높이다.
    pub fn to_screen(self, [x, y]: [f32; 2], [width, height]: [f32; 2]) -> [f32; 2] {
        match self {
            Self::Clockwise => [y, height - x],
            Self::Counterclockwise => [width - y, x],
        }
    }

    /// 화면의 네모 `[x, y, 폭, 높이]`가 패널의 어디에 놓이는지.
    pub(crate) fn to_panel(self, [x, y, w, h]: [i32; 4], [width, height]: [i32; 2]) -> [i32; 4] {
        match self {
            Self::Clockwise => [height - y - h, x, h, w],
            Self::Counterclockwise => [y, width - x - w, h, w],
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_som_one_turns_the_other_way() {
        assert_eq!(Mount::from_som_id("1\n"), Mount::Counterclockwise);
        for id in ["0\n", "3", "15", ""] {
            assert_eq!(Mount::from_som_id(id), Mount::Clockwise);
        }
    }

    #[test]
    fn corners_match_raylib() {
        let screen = [2160.0, 1080.0];
        // rcore_comma.c: y = height - X, x = Y
        assert_eq!(Mount::Clockwise.to_screen([1080.0, 0.0], screen), [0.0, 0.0]);
        assert_eq!(Mount::Clockwise.to_screen([0.0, 2160.0], screen), [2160.0, 1080.0]);
        // canonical_zero: y = X, x = width - Y
        assert_eq!(Mount::Counterclockwise.to_screen([0.0, 2160.0], screen), [0.0, 0.0]);
        assert_eq!(Mount::Counterclockwise.to_screen([1080.0, 0.0], screen), [2160.0, 1080.0]);
    }

    #[test]
    fn a_rectangle_lands_where_its_corners_do() {
        let screen = [2160, 1080];
        for mount in [Mount::Clockwise, Mount::Counterclockwise] {
            let [x, y, w, h] = mount.to_panel([300, 40, 500, 200], screen);
            assert_eq!([w, h], [200, 500]);
            let corner = |px: i32, py: i32| mount.to_screen([px as f32, py as f32], [2160.0, 1080.0]);
            let (a, b) = (corner(x, y), corner(x + w, y + h));
            assert_eq!([a[0].min(b[0]), a[1].min(b[1])], [300.0, 40.0]);
            assert_eq!([a[0].max(b[0]), a[1].max(b[1])], [800.0, 240.0]);
        }
    }
}
