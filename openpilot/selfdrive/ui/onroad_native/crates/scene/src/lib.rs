//! 그릴 것의 목록.
//!
//! `components`가 [`Painter`]로 [`Scene`]을 채우고 `raster`가 그대로 그린다.
//! 투영, 도형 나누기, 글자 폭 재기는 여기서 끝나고 화면이나 GPU 는 모른다.
//! 매 프레임 같은 `Scene`을 비워 다시 쓰므로 자리를 새로 잡지 않는다.

#![forbid(unsafe_code)]

mod color;
mod font;
mod geometry;
mod icon;
mod item;
mod lay;
mod mesher;
mod painter;
mod projection;
mod ribbon;
mod stroke;

pub use color::Rgba;
pub use font::{FontError, Fonts, GlyphRef, InkBounds, Run};
pub use geometry::{Point, Rect, Transform};
pub use icon::{Cap, IconBuilder, IconPart, PathOp};
pub use item::{
    CameraView, Glow, Glyph, IconItem, ImageId, ImageItem, Item, MeshItem, RoundRect, Scene, ShapeItem,
    ShapeStyle, TextItem, ThinMask, Under, Vertex,
};
pub use lay::{Lay, Slant};
pub use painter::{Axis, Painter, TextStyle};
pub use projection::{Lens, RoadProjection, View};
pub use ribbon::{At, Ribbon};
pub use stroke::StrokeStyle;
