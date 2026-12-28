use core::ops::Range;

use arrayvec::ArrayVec;

use crate::{IconPart, Lay, PathOp, Point, Rect, Rgba, Transform};

/// 삼각형 꼭짓점. 색은 투명도를 곱한 16비트 값이다.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[repr(C)]
pub struct Vertex {
    pub x: f32,
    pub y: f32,
    pub color: [u16; 4],
}

impl Vertex {
    #[inline]
    pub fn new(at: Point, color: Rgba, coverage: f32) -> Self {
        // 범위를 벗어난 값은 `as`가 0 과 65535 에 맞춘다.
        let color = color.premultiplied().map(|v| (v * coverage * 65535.0 + 0.5) as u16);
        Self { x: at.x, y: at.y, color }
    }

    /// 보이지 않는 꼭짓점. 부드러운 가장자리의 바깥쪽 끝이다.
    pub fn clear(at: Point) -> Self {
        Self { x: at.x, y: at.y, color: [0; 4] }
    }
}

/// 색이 꼭짓점마다 다른 삼각형들. 도로 위 띠와 색 번짐이 모두 이것이다.
#[derive(Clone, Debug, PartialEq)]
pub struct MeshItem {
    pub indices: Range<u32>,
    /// 글자 자리에서 얼마나 덜어내는지 0 ~ 1
    pub thin: f32,
    /// 앞차 박스 안을 비우는지
    pub hollow: bool,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ShapeStyle {
    Fill,
    /// 경계 안팎으로 반씩 걸친 선
    Stroke {
        width: f32,
    },
    /// 가장자리가 흐린 그림자
    Soft {
        sigma: f32,
    },
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ShapeItem {
    pub rect: Rect,
    pub radius: f32,
    pub color: Rgba,
    pub style: ShapeStyle,
}

/// 가운데가 밝고 끝이 완전히 사라지는 타원 빛.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Glow {
    pub center: Point,
    pub radius_x: f32,
    pub radius_y: f32,
    pub color: Rgba,
}

/// 글자와 그림 아래에 까는 어두운 외곽선과 그림자.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Under {
    pub color: Rgba,
    pub outline: f32,
    pub outline_alpha: f32,
    pub shadow_alpha: f32,
    pub shadow_shift: Point,
    pub shadow_sigma: f32,
}

/// 글자 하나. 자리는 화면 px 이고 기준선 왼쪽 끝이다. 눕힌 글자면 판 위의 자리다.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Glyph {
    pub font: u8,
    pub id: u16,
    pub x: f32,
    pub y: f32,
}

#[derive(Clone, Debug, PartialEq)]
pub struct TextItem {
    pub glyphs: Range<u32>,
    pub size: f32,
    pub weight: u16,
    pub color: Rgba,
    pub under: Option<Under>,
    pub lay: Option<Lay>,
}

/// 작은 그림. 모양이 같으면 `raster`가 한 번만 굽는다.
#[derive(Clone, Debug, PartialEq)]
pub struct IconItem {
    pub parts: Range<u32>,
    /// 눕힌 그림이면 판 위의 자리다
    pub origin: Point,
    pub color: Rgba,
    pub under: Option<Under>,
    pub lay: Option<Lay>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ImageId {
    Carrot,
    Experimental,
    Wheel,
    WheelCap,
    WheelLane,
    /// 사이드바의 버튼 그림. 기존 UI 의 파일을 그대로 쓴다
    SidebarSettings,
    SidebarCarrotWeb,
    SidebarMicrophone,
}

impl ImageId {
    pub const ALL: [Self; 8] = [
        Self::Carrot,
        Self::Experimental,
        Self::Wheel,
        Self::WheelCap,
        Self::WheelLane,
        Self::SidebarSettings,
        Self::SidebarCarrotWeb,
        Self::SidebarMicrophone,
    ];

    /// `onroad_native/assets/images`에서 본 자리.
    pub const fn file_name(self) -> &'static str {
        match self {
            Self::Carrot => "carrot.png",
            Self::Experimental => "experimental.png",
            Self::Wheel => "carrot-wheel.png",
            Self::WheelCap => "carrot-wheel-cap.png",
            Self::WheelLane => "carrot-wheel-lane.png",
            Self::SidebarSettings => "../../../../assets/images/button_settings.png",
            Self::SidebarCarrotWeb => "../../../../assets/icons/carrot_web.png",
            Self::SidebarMicrophone => "../../../../assets/icons/microphone.png",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ImageItem {
    pub image: ImageId,
    pub center: Point,
    pub width: f32,
    pub height: f32,
    /// 시계 방향 라디안
    pub rotation: f32,
    pub alpha: f32,
    /// 있으면 모양만 남기고 이 색으로 칠한다
    pub tint: Option<Rgba>,
    /// 있으면 그림 대신 흐린 그림자를 그린다(표준편차 px)
    pub blur: Option<f32>,
}

/// 카메라 영상을 놓을 자리와 색 보정.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CameraView {
    pub rect: Rect,
    /// 이 밖으로는 그리지 않는다
    pub clip: Rect,
    pub gamma: f32,
    pub saturation: f32,
    pub contrast: f32,
    pub offset: f32,
    pub brightness: f32,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct RoundRect {
    pub rect: Rect,
    pub radius: f32,
}

/// 도로 그림을 덜어낼 글자 자리와 비울 앞차 자리. 화면 px 이다.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ThinMask {
    pub areas: ArrayVec<Rect, 20>,
    /// 가장자리 흐림의 표준편차
    pub sigma: f32,
    pub radius: f32,
    pub hole: Option<RoundRect>,
    pub hole_strength: f32,
}

#[derive(Clone, Debug, PartialEq)]
pub enum Item {
    Mesh(MeshItem),
    Shape(ShapeItem),
    Glow(Glow),
    Text(TextItem),
    Icon(IconItem),
    Image(ImageItem),
    /// 다음 항목부터 이 안에만 그린다. `None`이면 화면 전체
    Clip(Option<Rect>),
}

/// 한 화면. 아래에서 위로 쌓는다.
#[derive(Clone, Debug, Default)]
pub struct Scene {
    pub width: f32,
    pub height: f32,
    pub background: Rgba,
    pub camera: Option<CameraView>,
    pub thin: ThinMask,
    /// 새 [`Painter`](crate::Painter)가 시작하는 자리. 화면 한쪽을 다른 것에 내줄 때 옮긴다
    pub base: Transform,
    /// 화면을 통째로 키운 배율. [`enlarge`](Self::enlarge)로 정하고 비워도 남는다
    pub enlarged: Transform,
    pub items: Vec<Item>,
    pub vertices: Vec<Vertex>,
    pub indices: Vec<u32>,
    pub glyphs: Vec<Glyph>,
    pub icon_parts: Vec<IconPart>,
    pub icon_ops: Vec<PathOp>,
}

impl Scene {
    /// 다음 [`begin`](Self::begin)부터 모든 자리와 크기를 `k`배로 담는다. 화면의 폭과 높이도 그만큼 바뀐다.
    ///
    /// 그릴 면의 px 이 화면 크기와 다를 때 쓴다. 다 그린 것을 늘이는 대신 그 크기로 다시 담으므로 글자와 선이 또렷하고
    /// 선 가장자리의 부드러운 폭도 그대로 1px 이다. 컴포넌트는 배율을 모른다.
    pub fn enlarge(&mut self, k: f32) {
        self.enlarged = Transform { scale: k, dx: 0.0, dy: 0.0 };
    }

    /// 비우고 새 화면을 시작한다. 잡아 둔 자리는 그대로 쓴다.
    pub fn begin(&mut self, width: f32, height: f32, background: Rgba) {
        // 키운 화면은 px 단위로 줄여 맞춘다. 마지막 줄이 반만 덮이지 않게 한다.
        let size =
            |v: f32| if self.enlarged.scale == 1.0 { v } else { (v * self.enlarged.scale + 0.01).floor() };
        (self.width, self.height) = (size(width), size(height));
        self.background = background;
        self.camera = None;
        self.base = Transform::default();
        self.thin.areas.clear();
        self.thin.hole = None;
        self.items.clear();
        self.vertices.clear();
        self.indices.clear();
        self.glyphs.clear();
        self.icon_parts.clear();
        self.icon_ops.clear();
    }
}
