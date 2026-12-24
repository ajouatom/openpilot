//! lanemode · laneless. 차선을 보고 달리는지 길 전체를 보고 달리는지를 길 위에 눕혀 늘 적는다.
//! 따라가는 두 선은 내 앞에서 밝다.

use arrayvec::ArrayVec;
use scene::{Lay, Painter, Point, Ribbon};

use crate::layout::Layout;
use crate::road::RoadScene;
use crate::road::curve_wall::{HALF, smooth};
use crate::tokens::lane_mode::C3 as T;
use crate::{Change, Look, Ui, lerp, point_at};

/// 자리를 옮길 때 20 Hz 한 프레임 뒤에 남는 거리
const KEEP: f32 = 0.75;

#[derive(Debug, Default)]
pub struct LaneMode {
    /// 시각과 글자 밑줄 자리
    last: Option<(f64, f32)>,
}

impl LaneMode {
    /// `shift`는 길을 따라 옆으로 옮길 px 이다.
    pub fn draw(&mut self, ui: &Ui<'_>, layout: &Layout, shift: f32, p: &mut Painter<'_>) {
        let y = self.follow(ui.time, layout.dock.label_y);
        let lay = Lay {
            middle: (ui.width() / 2.0 + shift).round(),
            top: (y - T.baseline * T.height / T.depth).round(),
            depth: T.depth,
            height: T.height,
            far: T.far,
            near: T.near,
        };
        let word = if ui.now.road.lane_mode { "lanemode" } else { "laneless" };
        // 길에 묻히지 않게 늘 흰색에 가깝게 둔다.
        ui.text(&mut p.laid(lay), word, 0.0, T.baseline, Look::value(T.size, T.ink).centered());
    }

    /// 차로 안내가 나오고 들어갈 때 미끄러지듯 옮긴다.
    fn follow(&mut self, time: f64, goal: f32) -> f32 {
        let y = match self.last {
            Some((last, y)) if (0.0..=0.35).contains(&(time - last)) => {
                lerp(goal, y, KEEP.powf((time - last) as f32 * 20.0))
            }
            _ => goal,
        };
        self.last = Some((time, y));
        y
    }
}

/// 불빛을 나누는 줄 수
const ROWS: usize = 14;

/// 무엇을 보고 달리는지. laneless 는 길의 두 선, lanemode 는 두 차선이 내 앞에서 밝다.
#[derive(Debug, Default)]
pub struct GuideLight {
    changed: Change<bool>,
}

impl GuideLight {
    pub fn draw(&mut self, ui: &Ui<'_>, scene: &RoadScene<'_>, p: &mut Painter<'_>) {
        let road = scene.road;
        if !ui.is_c3() || road.path.len() < 2 {
            return;
        }
        // 막 바뀌었을 때 더 밝다.
        let fresh = 1.0 + T.light_fresh * self.changed.follow(ui, Some(road.lane_mode));
        let ink = scene.path_ink(ui).mix(T.ink, T.light_mix);
        let distances: [f32; ROWS] = core::array::from_fn(|i| lerp(2.6, 14.5, i as f32 / (ROWS - 1) as f32));
        for (side, line) in [(-1.0, &road.lanes[1]), (1.0, &road.lanes[2])] {
            if road.lane_mode && line.len() < 2 {
                continue;
            }
            let middle = |x: f32| match road.lane_mode {
                true => point_at(line, x).y - point_at(&road.path, x).y,
                false => side * HALF,
            };
            for (half, alpha) in [(T.glow_half, T.glow_alpha), (T.light_half, T.light_alpha)] {
                let edge = |x: f32, by: f32| scene.on_path(x, middle(x) + by, 0.0);
                let rows = distances.iter().map(|&x| Some([edge(x, -half)?, edge(x, half)?]));
                let Some(rows) = rows.collect::<Option<ArrayVec<_, ROWS>>>() else { continue };
                p.even_ribbon(Ribbon::new(&rows), |row| {
                    ink.alpha((alpha * fresh * smooth((14.5 - distances[row]) / 9.0)).min(1.0))
                });
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::layout::SpeedMemory;
    use crate::ui::testing::{fonts, ui};
    use model::{Device, UiSnapshot};
    use scene::{Item, Scene};

    #[test]
    fn the_word_slides_to_its_new_place() {
        let mut word = LaneMode::default();
        assert_eq!(word.follow(1.0, 1032.0), 1032.0);
        assert!((word.follow(1.05, 984.0) - 1020.0).abs() < 0.01);
        // 오래 끊겼거나 되감으면 바로 그 자리다.
        assert_eq!(word.follow(2.0, 984.0), 984.0);
        assert_eq!(word.follow(1.0, 1032.0), 1032.0);
    }

    #[test]
    fn moving_along_the_road_does_not_change_the_letters() {
        let (fonts, now) = (fonts(), UiSnapshot::default());
        let ui = ui(&now, Device::C3, 0.0, &fonts);
        let layout = Layout::new(&ui, &mut SpeedMemory::default());
        let [still, moved] = [0.0, 41.4].map(|shift| {
            let mut scene = Scene::default();
            LaneMode::default().draw(&ui, &layout, shift, &mut Painter::new(&mut scene));
            let [Item::Text(text)] = &scene.items[..] else { panic!("글자 하나") };
            (text.lay.unwrap().middle, scene.glyphs)
        });
        assert_eq!(moved.0 - still.0, 41.0);
        assert_eq!(moved.1, still.1);
    }
}
