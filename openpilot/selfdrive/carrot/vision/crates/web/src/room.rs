use components::{Room, size};
use model::Device;

/// 웹은 늘 이 배치로 그린다.
pub const LAYOUT: Device = Device::C3;

/// 화면의 1px 이 웹에서 적어도 이만큼은 되어야 가장 작은 글자까지 읽힌다(CSS px).
const LEAST_SCALE: f32 = 0.3;
/// 꼭 보여야 하는 것이 서로 닿지 않고 놓이는 가장 작은 화면
const LEAST_ROOM: Room = Room { width: 1300.0, height: 620.0 };

/// 보이는 크기에 맞는 화면. 넓으면 기기와 같은 크기의 글자이고, 좁으면 글자를 키우고 덜 보여 준다.
pub fn room(width: f32, height: f32) -> Room {
    let (whole_width, whole_height) = size(LAYOUT);
    let whole = (width / whole_width).min(height / whole_height);
    let least = (width / LEAST_ROOM.width).min(height / LEAST_ROOM.height).min(LEAST_SCALE);
    let scale = whole.max(least);
    let wide = (width / scale).round();
    let high = height * wide / width;
    // 거의 같으면 기기의 화면 그대로다.
    Room { width: wide, height: if (high - whole_height).abs() < 1.0 { whole_height } else { high } }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn small_places_get_bigger_letters_and_large_ones_the_whole_screen() {
        let shown = |width, height| {
            let room = room(width, height);
            (room.width, room.height.round())
        };
        assert_eq!(shown(1280.0, 640.0), (2160.0, 1080.0));
        assert_eq!(shown(844.0, 390.0), (2337.0, 1080.0));
        assert_eq!(shown(390.0, 195.0), (1300.0, 650.0));
        assert_eq!(shown(390.0, 700.0), (1300.0, 2333.0));
        assert_eq!(shown(320.0, 160.0), (1300.0, 650.0));
    }
}
