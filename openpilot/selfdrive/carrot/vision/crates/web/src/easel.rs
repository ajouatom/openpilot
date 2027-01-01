use std::fmt::Display;
use std::rc::Rc;

use components::{Eye, Frame, Framing, Layers, Room, Screen};
use model::UiSnapshot;
use raster::gles::{Renderer, Target, Turn, Video};
use raster::{Assets, Stage, glow};
use scene::{Fonts, ImageId, Scene};

use crate::room::{LAYOUT, room};
use crate::tidy::tidy;

/// 마지막으로 만든 화면의 값. 크기가 바뀌면 이것으로 다시 만든다.
struct Shown {
    snapshot: UiSnapshot,
    time: f64,
    video: Option<Eye>,
}

/// 캔버스에 맞춰 준비한 것.
struct Board {
    room: Room,
    framing: Framing,
    scale: f32,
    stage: Stage,
    renderer: Renderer,
}

pub struct Easel {
    gl: Rc<glow::Context>,
    fonts: Fonts,
    assets: Assets,
    language: &'static str,
    screen: Screen,
    scene: Scene,
    board: Option<Board>,
    shown: Option<Shown>,
}

fn text(error: impl Display) -> String {
    error.to_string()
}

impl Easel {
    pub fn new(font: Vec<u8>, language: &'static str) -> Result<Self, String> {
        Ok(Self {
            gl: Rc::new(glow::Context::new()),
            fonts: Fonts::new(font, Vec::new()).map_err(text)?,
            assets: Assets::from_bytes(picture).map_err(text)?,
            language,
            screen: Screen::new(LAYOUT, language),
            scene: Scene::default(),
            board: None,
            shown: None,
        })
    }

    /// 보이는 크기(CSS px)와 캔버스의 폭(px). 비율은 자유다. 캔버스의 높이를 준다.
    pub fn resize(&mut self, width: f32, height: f32, pixels: u32, framing: Framing) -> Result<u32, String> {
        let room = room(width, height);
        let scale = pixels as f32 / room.width;
        let height = (room.height * scale + 0.01) as u32;
        if let Some(board) = &mut self.board
            && board.room == room
            && board.scale == scale
        {
            if board.framing != framing {
                board.framing = framing;
                self.screen.frame(framing);
                self.compose();
            }
            return Ok(height);
        }
        let stage = Stage::enlarged(self.assets.clone(), room.width, scale);
        let renderer = match self.board.take() {
            Some(board) => board.renderer,
            None => Renderer::new(self.gl.clone(), &stage).map_err(text)?,
        };
        self.board = Some(Board { room, framing, scale, stage, renderer });
        self.scene.enlarge(scale);
        self.screen.resize(room);
        self.screen.frame(framing);
        self.compose();
        Ok(height)
    }

    /// 화면의 기억을 비운다. 다음 값부터 새로 시작한다.
    pub fn reset(&mut self) {
        self.screen = Screen::new(LAYOUT, self.language);
        if let Some(board) = &self.board {
            self.screen.resize(board.room);
            self.screen.frame(board.framing);
        }
    }

    /// 값 한 벌로 화면을 만든다. `video`는 그 아래 깔 영상의 카메라다.
    pub fn step(&mut self, mut snapshot: UiSnapshot, time: f64, video: Option<Eye>) {
        tidy(&mut snapshot);
        self.shown = Some(Shown { snapshot, time, video });
        self.compose();
    }

    fn compose(&mut self) {
        let Some(Shown { snapshot, time, video }) = &self.shown else { return };
        let frame = Frame { snapshot, time: *time, video: *video, layers: Layers::default() };
        self.screen.compose(frame, &self.fonts, &mut self.scene);
    }

    /// 내비 앱이 목적지로 안내하는 중인지.
    pub fn is_guided(&self) -> bool {
        let turn = self.shown.as_ref().and_then(|shown| shown.snapshot.navigation.turn.as_ref());
        turn.is_some_and(|turn| turn.goal_distance > 0.0)
    }

    /// 마지막으로 만든 화면을 칠한다. 만든 것이 없으면 그대로 둔다.
    pub fn draw(&mut self, video: Option<glow::Texture>) -> Result<(), String> {
        let (Some(board), Some(shown)) = (&mut self.board, &self.shown) else { return Ok(()) };
        let video = video.filter(|_| shown.video.is_some()).map_or(Video::None, Video::Texture);
        let target = Target {
            framebuffer: None,
            width: self.scene.width as i32,
            height: self.scene.height as i32,
            turn: Turn::Upright,
        };
        board.renderer.draw(&self.scene, &self.fonts, &mut board.stage, video, target).map_err(text)
    }
}

macro_rules! picture {
    ($name:literal) => {
        include_bytes!(concat!("../../../../../ui/onroad_native/assets/images/", $name))
    };
}

fn picture(image: ImageId) -> &'static [u8] {
    match image {
        ImageId::Carrot => picture!("carrot.png"),
        ImageId::Experimental => picture!("experimental.png"),
        ImageId::Wheel => picture!("carrot-wheel.png"),
        ImageId::WheelCap => picture!("carrot-wheel-cap.png"),
        ImageId::WheelLane => picture!("carrot-wheel-lane.png"),
        ImageId::SidebarSettings => picture!("../../../../assets/images/button_settings.png"),
        ImageId::SidebarCarrotWeb => picture!("../../../../assets/icons/carrot_web.png"),
        ImageId::SidebarMicrophone => picture!("../../../../assets/icons/microphone.png"),
    }
}
