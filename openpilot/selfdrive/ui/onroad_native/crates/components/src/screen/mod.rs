//! 컴포넌트를 정해진 순서로 쌓아 한 화면을 만든다.

mod c3;
mod c4;
pub(crate) mod road;
mod touch;

use model::{Device, ImpactFeedback, UiSnapshot};
use scene::{Fonts, Painter, Point, Rect, Scene, Transform};

use crate::ambient::AmbientFollower;
use crate::layout::{CarrotCorner, Memory};
use crate::road::{Eye, Framing};
use crate::shell::impact::Impact;
use crate::shell::{Language, bridge_badge, sidebar};
use crate::tokens::{carrot_mark, color, layout};
use crate::{Layers, Room, Ui, Words};
pub use touch::{Action, Press};
use touch::{Mark, Touch};

/// 기기의 화면 크기(px).
pub const fn size(device: Device) -> (f32, f32) {
    match device {
        Device::C3 => (layout::c3::WIDTH, layout::c3::HEIGHT),
        Device::C4 => (layout::c4::WIDTH, layout::c4::HEIGHT),
    }
}

/// 한 화면을 만드는 데 드는 것.
#[derive(Clone, Copy)]
pub struct Frame<'a> {
    pub snapshot: &'a UiSnapshot,
    /// 초. 늘 앞으로 간다. 되감으면 움직임을 새로 시작한다
    pub time: f64,
    /// 준비된 영상의 카메라. 카메라를 바꾸는 사이에는 바라는 카메라와 다를 수 있다
    pub video: Option<Eye>,
    pub layers: Layers,
}

impl Frame<'_> {
    /// 도로 좌표를 맞출 카메라.
    fn eye(&self, device: Device) -> Eye {
        self.video.unwrap_or_else(|| Eye::wanted(self.snapshot, device, Eye::Road))
    }
}

enum Parts {
    C3(Box<c3::Parts>),
    C4(Box<c4::Parts>),
}

/// 화면 하나와 그 기억. 같은 값과 시각을 차례로 주면 늘 같은 그림이 나온다.
pub struct Screen {
    device: Device,
    room: Room,
    framing: Framing,
    words: &'static Words,
    ambient: AmbientFollower,
    memory: Memory,
    parts: Parts,
    language: Language,
    touch: Touch,
    impact: Impact,
    /// 마지막으로 그린 당근 자리
    mark: Option<Mark>,
}

impl Screen {
    pub fn new(device: Device, language: &str) -> Self {
        let parts = match device {
            Device::C3 => Parts::C3(Box::default()),
            Device::C4 => Parts::C4(Box::default()),
        };
        Self {
            device,
            room: Room::of(device),
            framing: Framing::default(),
            words: Words::for_language(language),
            ambient: AmbientFollower::default(),
            memory: Memory::default(),
            parts,
            language: Language::from_code(language),
            touch: Touch::default(),
            impact: Impact::default(),
            mark: None,
        }
    }

    pub fn device(&self) -> Device {
        self.device
    }

    /// 기기의 화면과 다른 크기로 그린다. C3 배치만 크기를 따른다.
    pub fn resize(&mut self, room: Room) {
        if let Parts::C3(parts) = &mut self.parts
            && self.room != room
        {
            self.room = room;
            parts.forget_places();
        }
    }

    /// 카메라와 도로 그림의 크기만 바꾼다. 글자는 그대로다. C3 배치만 따른다.
    pub fn frame(&mut self, framing: Framing) {
        if let Parts::C3(parts) = &mut self.parts
            && self.framing != framing
        {
            self.framing = framing;
            parts.forget_places();
        }
    }

    /// 지금 화면을 `scene`에 새로 담는다.
    pub fn compose(&mut self, frame: Frame<'_>, fonts: &Fonts, scene: &mut Scene) {
        let Room { width, height } = self.room;
        scene.begin(width, height, color::CANVAS);
        let ambient = self.ambient.follow(frame.snapshot.light, frame.time);
        self.touch.watch(frame.snapshot);
        let open = self.touch.sidebar_open;
        let ui = Ui::new(frame.snapshot, self.device, frame.time, ambient, self.words, fonts)
            .within(self.room)
            .framed(self.framing)
            .beside_sidebar(open)
            .covered_to(self.impact.covers(frame.snapshot, self.device))
            .speaking(self.language);
        let road = Rect::new(width - ui.whole_width(), 0.0, ui.whole_width(), height);
        scene.base = Transform { dx: road.x, ..Transform::default() };
        match &mut self.parts {
            Parts::C3(parts) => parts.draw(&ui, &frame, &mut self.memory, scene),
            Parts::C4(parts) => parts.draw(&ui, &frame, &mut self.memory, scene),
        }
        scene.base = Transform::default();
        self.mark = ui.is_c3().then(|| {
            let corner = CarrotCorner::new(&ui);
            Mark { center: Point::new(road.x + corner.x, corner.y), radius: carrot_mark::C3.size / 2.0 }
        });
        if frame.layers.picked {
            return;
        }
        let p = &mut Painter::new(scene);
        if frame.snapshot.drive.started {
            bridge_badge::draw(&ui, road, self.memory.cards.areas(), p);
        }
        if open {
            sidebar::draw(&ui, self.language, self.touch.pressed(), p);
        }
        self.impact.draw(&ui, self.language, p);
    }

    /// 마지막으로 만든 화면이 정말 나간 뒤에 부른다. `time`은 `CLOCK_MONOTONIC` 초다.
    pub fn presented(&mut self, time: f64) -> Option<ImpactFeedback> {
        self.impact.presented(time)
    }

    /// 손가락 하나가 닿거나 움직이거나 떨어졌다. `at`은 화면 px 이다.
    pub fn touch(&mut self, now: &UiSnapshot, press: Press, at: Point) -> Option<Action> {
        if let Some(feedback) = self.impact.touch(now) {
            self.touch.forget();
            return Some(Action::Impact(feedback));
        }
        let action = self.touch.follow(now, self.device, self.mark, press, at);
        // C4 에서 차량 값이 보이면 첫 탭은 그 이름을 알려주는 데 쓴다.
        if let (Parts::C4(parts), Some(Action::Tapped)) = (&mut self.parts, action)
            && parts.side_column.name_rows(now)
        {
            return None;
        }
        action
    }

    /// 그리지 않고 쉬는 동안에도 부른다. 주행이 끝나고 새로 시작한 것을 놓치지 않게 한다.
    pub fn rest(&mut self, now: &UiSnapshot) {
        self.touch.watch(now);
    }

    /// 화면을 놓을 때. 다시 쥐기 전에 뗀 손가락은 알 수 없다.
    pub fn forget_touch(&mut self) {
        self.touch.forget();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Layer;
    use crate::ui::testing::fonts;
    use model::{Alert, AlertSize, Lead, Line, MonitorState, Point3};

    #[test]
    fn an_empty_snapshot_draws_on_both_devices() {
        let fonts = fonts();
        for device in [Device::C3, Device::C4] {
            for started in [false, true] {
                let mut snapshot = UiSnapshot::default();
                snapshot.drive.started = started;
                let mut scene = Scene::default();
                let frame = Frame { snapshot: &snapshot, time: 1.0, video: None, layers: Layers::default() };
                Screen::new(device, "ko").compose(frame, &fonts, &mut scene);
                assert_eq!((scene.width, scene.height), size(device));
            }
        }
    }

    /// 급한 때일수록 속도와 앞차는 남고, 상태와 표지판이 자리를 내준다.
    #[test]
    fn an_alert_keeps_the_speed_and_the_lead() {
        let fonts = fonts();
        let drawn = |device, size, layer| {
            let mut snapshot = UiSnapshot::default();
            snapshot.drive.started = true;
            snapshot.road.path = (0..33).map(|i| Point3 { x: i as f32 * 3.0, y: 0.0, z: 1.2 }).collect();
            snapshot.road.lead = Some(Lead { distance: 30.0, ..Lead::default() });
            snapshot.monitor.state = MonitorState::Tracking;
            snapshot.drive.alert =
                Some(Alert { text1: "핸들을 잡으세요".into(), size, ..Alert::default() });
            let mut scene = Scene::default();
            let frame = Frame { snapshot: &snapshot, time: 1.0, video: None, layers: Layers::only([layer]) };
            Screen::new(device, "ko").compose(frame, &fonts, &mut scene);
            !scene.glyphs.is_empty() || !scene.icon_parts.is_empty()
        };
        for size in [AlertSize::Small, AlertSize::Mid, AlertSize::Full] {
            for device in [Device::C3, Device::C4] {
                for layer in [Layer::Speed, Layer::DriveMode, Layer::LeadBox, Layer::Alert] {
                    assert!(drawn(device, size, layer), "{device:?} {size:?} {layer:?}");
                }
                assert!(!drawn(device, size, Layer::LinkStatus), "{device:?} {size:?}");
                assert_eq!(drawn(device, size, Layer::DriverMonitor), device == Device::C3, "{size:?}");
                let has_clock = device == Device::C3 && size != AlertSize::Full;
                assert_eq!(drawn(device, size, Layer::Clock), has_clock, "{device:?} {size:?}");
            }
        }
    }

    /// 돌리거나 모양을 바꾼 바로 다음 화면부터 앞차 위에 있다.
    #[test]
    fn another_size_moves_the_lead_box_at_once() {
        let fonts = fonts();
        let mut snapshot = UiSnapshot::default();
        snapshot.drive.started = true;
        snapshot.road.path = (0..33).map(|i| Point3 { x: i as f32 * 3.0, y: 0.0, z: 1.2 }).collect();
        snapshot.road.lead = Some(Lead { distance: 30.0, ..Lead::default() });
        let (wide, tall) = (Room { width: 1300.0, height: 650.0 }, Room { width: 1300.0, height: 2333.0 });
        let last = |rooms: [Room; 40]| {
            let (mut screen, mut scene) = (Screen::new(Device::C3, "ko"), Scene::default());
            for (i, room) in rooms.into_iter().enumerate() {
                screen.resize(room);
                let time = 1.0 + i as f64 * 0.05;
                let layers = Layers::only([Layer::LeadBox]);
                screen.compose(Frame { snapshot: &snapshot, time, video: None, layers }, &fonts, &mut scene);
            }
            scene.glyphs.clone()
        };
        let turned = core::array::from_fn(|i| if i < 39 { wide } else { tall });
        assert_eq!(last(turned), last([tall; 40]));
        assert_ne!(last(turned), last([wide; 40]));
    }

    /// 영상의 크기를 바꾸면 도로 그림만 따라가고 글자는 그대로다.
    #[test]
    fn the_camera_size_leaves_the_texts_alone() {
        let fonts = fonts();
        let mut snapshot = UiSnapshot::default();
        snapshot.drive.started = true;
        snapshot.road.path = (0..33).map(|i| Point3 { x: i as f32 * 3.0, y: 0.0, z: 1.2 }).collect();
        for room in [Room { width: 2337.0, height: 1080.0 }, Room { width: 1300.0, height: 2333.0 }] {
            let drawn = |framing, layer| {
                let (mut screen, mut scene) = (Screen::new(Device::C3, "ko"), Scene::default());
                screen.resize(room);
                screen.frame(framing);
                let layers = Layers::only([layer]);
                screen.compose(
                    Frame { snapshot: &snapshot, time: 1.0, video: Some(Eye::Road), layers },
                    &fonts,
                    &mut scene,
                );
                (scene.glyphs.clone(), scene.vertices.iter().map(|v| [v.x, v.y]).collect::<Vec<_>>())
            };
            let [whole, fill] = [Framing::Whole(1.0), Framing::Fill];
            assert_eq!(drawn(whole, Layer::Speed), drawn(fill, Layer::Speed));
            assert_ne!(drawn(whole, Layer::Path).1, drawn(fill, Layer::Path).1);
        }
    }

    /// 길과 차선, 앞차 거리는 카메라 영상 밖의 검은 바탕으로 나가지 않는다.
    #[test]
    fn the_road_stays_inside_the_picture() {
        let fonts = fonts();
        let mut snapshot = UiSnapshot::default();
        snapshot.drive.started = true;
        snapshot.road.path = (0..33).map(|i| Point3 { x: i as f32 * 3.0, y: 0.0, z: 1.2 }).collect();
        let shape = 1928.0 / 1208.0;
        for (width, height) in [(1300.0_f32, 2333.0_f32), (2337.0, 1080.0)] {
            for (framing, share) in
                [(Framing::Whole(0.94), 0.94), (Framing::Whole(1.0), 1.0), (Framing::Fill, 0.0)]
            {
                let w = width.min(height * shape) * share;
                let (w, h) = if share == 0.0 { (width, height) } else { (w, w / shape) };
                let picture = Rect::new((width - w) / 2.0, (height - h) / 2.0, w, h).grown(0.5);
                for distance in [2.0, 5.0, 12.0, 60.0] {
                    snapshot.road.lead = Some(Lead { distance, ..Lead::default() });
                    let (mut screen, mut scene) = (Screen::new(Device::C3, "ko"), Scene::default());
                    screen.resize(Room { width, height });
                    screen.frame(framing);
                    let layers = Layers::only([Layer::Path, Layer::LeadBox]);
                    let frame = Frame { snapshot: &snapshot, time: 1.0, video: Some(Eye::Road), layers };
                    screen.compose(frame, &fonts, &mut scene);
                    let clip = scene.items.iter().find_map(|item| match item {
                        scene::Item::Clip(rect) => *rect,
                        _ => None,
                    });
                    let clip = clip.unwrap();
                    assert!((clip.w + 1.0 - picture.w).abs() < 0.5 && (clip.h + 1.0 - picture.h).abs() < 0.5);
                    assert!(!scene.glyphs.is_empty());
                    for glyph in &scene.glyphs {
                        let is_in = (picture.x..picture.right()).contains(&glyph.x)
                            && (picture.y..picture.bottom()).contains(&glyph.y);
                        assert!(is_in, "{framing:?} {distance}m");
                    }
                }
            }
        }
    }

    /// 아주 가까운 것은 바닥이 화면 아래로 나가도 사라지면 안 된다.
    #[test]
    fn things_right_in_front_stay_on_the_screen() {
        let fonts = fonts();
        let line: Line = (0..33).map(|i| Point3 { x: i as f32 * 3.0, y: 0.0, z: 1.2 }).collect();
        for device in [Device::C3, Device::C4] {
            for distance in [0.5, 1.5, 3.0, 5.0, 30.0] {
                for layer in [Layer::LeadBox, Layer::StopCone] {
                    let mut snapshot = UiSnapshot::default();
                    snapshot.drive.started = true;
                    snapshot.road.path = line.clone();
                    match layer {
                        Layer::StopCone => snapshot.road.stop_object = Some(distance),
                        _ => snapshot.road.lead = Some(Lead { distance, ..Lead::default() }),
                    }
                    let mut scene = Scene::default();
                    let layers = Layers::only([layer]);
                    let mut screen = Screen::new(device, "ko");
                    // 나타나는 움직임이 끝날 때까지 이어서 그린다.
                    for step in 0..40 {
                        let time = 1.0 + f64::from(step) * 0.05;
                        let frame = Frame { snapshot: &snapshot, time, video: None, layers };
                        screen.compose(frame, &fonts, &mut scene);
                    }
                    let (w, h) = size(device);
                    let seen = |v: &&scene::Vertex| {
                        (0.0..w).contains(&v.x) && (0.0..h).contains(&v.y) && v.color[3] > 0
                    };
                    assert!(
                        scene.vertices.iter().filter(seen).count() > 8,
                        "{device:?} {layer:?} {distance}m"
                    );
                }
            }
        }
    }
}
