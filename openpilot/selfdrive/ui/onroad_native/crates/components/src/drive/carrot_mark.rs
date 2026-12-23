//! 당근 표시. C3 는 당근 얼굴, C4 는 조향각만큼 도는 핸들이다.

use scene::{ImageId, Painter, Point, Rgba};

use super::steer_load::SteerLoad;
use crate::Ui;
use crate::layout::CarrotCorner;
use crate::tokens::carrot_mark;

#[derive(Debug, Default)]
pub struct CarrotMark {
    load: SteerLoad,
}

impl CarrotMark {
    pub fn draw(&mut self, ui: &Ui<'_>, p: &mut Painter<'_>) {
        if ui.is_c3() {
            draw_face(ui, p);
        } else {
            draw_wheel(ui, self.load.follow(ui), p);
        }
    }
}

/// 보여줄 얼굴과 진하기. 켤 수 없을 때는 옅어진다.
pub fn resolve_face(ui: &Ui<'_>) -> (ImageId, f32) {
    let drive = &ui.now.drive;
    let ready = drive.engageable || drive.engaged || drive.experimental_mode;
    (
        if drive.experimental_mode { ImageId::Experimental } else { ImageId::Carrot },
        if ready { 1.0 } else { carrot_mark::c3::DIM_ALPHA },
    )
}

fn draw_face(ui: &Ui<'_>, p: &mut Painter<'_>) {
    let t = carrot_mark::C3;
    let (image, alpha) = resolve_face(ui);
    let CarrotCorner { x, y, .. } = CarrotCorner::new(ui);
    let shadow = t.under.alpha(carrot_mark::c3::SHADOW_ALPHA);
    let mut p = p.faded(alpha);
    p.image(image, Point::new(x, y + carrot_mark::c3::SHADOW_Y), t.size, t.size)
        .shadow(shadow, carrot_mark::c3::SHADOW_BLUR)
        .draw();
    p.image(image, Point::new(x, y), t.size, t.size).draw();
}

/// 핸들이 알리는 것.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Wheel {
    /// 핸들을 잡으라는 경고
    Critical,
    Steering {
        color: Rgba,
        /// 양옆 차선 두 줄. lanemode 다
        lanes: bool,
    },
}

pub fn resolve_wheel(ui: &Ui<'_>, load: f32) -> Wheel {
    let t = carrot_mark::C4;
    if ui.now.drive.alert.as_ref().is_some_and(|alert| alert.steer_required) {
        return Wheel::Critical;
    }
    let color = match ui.now.drive.lat_active {
        false => t.off,
        true if load.abs() > carrot_mark::c4::LIMIT_AT => t.limit,
        true => t.on,
    };
    Wheel::Steering { color, lanes: ui.now.road.lane_mode }
}

fn draw_wheel(ui: &Ui<'_>, load: f32, p: &mut Painter<'_>) {
    let size = carrot_mark::C4.size;
    let center = Point::new(carrot_mark::c4::CENTER_X, carrot_mark::C4.center_y);
    let turn = -ui.now.car.steering_angle_deg.to_radians();
    let wheel = |image, tint| Picture { image, tint, center, width: size, turn };
    match resolve_wheel(ui, load) {
        Wheel::Critical => wheel(ImageId::WheelCritical, None).draw(p),
        Wheel::Steering { color, lanes } => {
            if lanes {
                // 차선은 핸들과 함께 돌지 않는다.
                let center = Point::new(center.x, center.y - size * carrot_mark::c4::LANE_LIFT);
                let (image, tint) = (ImageId::WheelLane, Some(color));
                Picture { image, tint, center, width: size * 2.0, turn: 0.0 }.draw(p);
            }
            wheel(ImageId::Wheel, Some(color)).draw(p);
            p.image(ImageId::WheelCap, center, size, size).rotated(turn).draw();
        }
    }
}

/// 네 방향으로 조금씩 밀어 깐 어두운 밑그림 위에 놓는 그림.
struct Picture {
    image: ImageId,
    /// 없으면 그림 색 그대로
    tint: Option<Rgba>,
    center: Point,
    width: f32,
    turn: f32,
}

impl Picture {
    fn draw(&self, p: &mut Painter<'_>) {
        let t = carrot_mark::C4;
        let (sin, cos) = self.turn.sin_cos();
        let offset = carrot_mark::c4::UNDER_OFFSET;
        for (x, y) in [(offset, 0.0), (-offset, 0.0), (0.0, offset), (0.0, -offset)] {
            let at = Point::new(self.center.x + x * cos - y * sin, self.center.y + x * sin + y * cos);
            p.image(self.image, at, self.width, t.size)
                .rotated(self.turn)
                .tinted(t.under)
                .faded(t.under_alpha)
                .draw();
        }
        let top = p.image(self.image, self.center, self.width, t.size).rotated(self.turn);
        match self.tint {
            Some(color) => top.tinted(color).draw(),
            None => top.draw(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ui::testing::{fonts, ui};
    use model::{Alert, Device, UiSnapshot};

    #[test]
    fn the_face_dims_when_it_cannot_engage() {
        let fonts = fonts();
        let face = |engageable, experimental| {
            let mut now = UiSnapshot::default();
            (now.drive.engageable, now.drive.experimental_mode) = (engageable, experimental);
            resolve_face(&ui(&now, Device::C3, 0.0, &fonts))
        };
        assert_eq!(face(false, false), (ImageId::Carrot, carrot_mark::c3::DIM_ALPHA));
        assert_eq!(face(true, false), (ImageId::Carrot, 1.0));
        assert_eq!(face(false, true), (ImageId::Experimental, 1.0));
    }

    #[test]
    fn the_wheel_color_follows_steering_and_its_limit() {
        let fonts = fonts();
        let t = carrot_mark::C4;
        let wheel = |lat_active, load, steer_required| {
            let mut now = UiSnapshot::default();
            now.drive.lat_active = lat_active;
            now.drive.alert = Some(Alert { steer_required, ..Alert::default() });
            resolve_wheel(&ui(&now, Device::C4, 0.0, &fonts), load)
        };
        let steering = |color| Wheel::Steering { color, lanes: false };
        assert_eq!(wheel(false, 1.0, false), steering(t.off));
        assert_eq!(wheel(true, 0.8, false), steering(t.on));
        assert_eq!(wheel(true, -0.9, false), steering(t.limit));
        assert_eq!(wheel(true, 0.0, true), Wheel::Critical);
    }
}
