use crate::item::{
    CameraView, Glow, ImageItem, Item, MeshItem, RoundRect, ShapeItem, ShapeStyle, TextItem, Under,
};
use crate::lay::Place;
use crate::stroke::stroke_rows;
use crate::{
    At, Glyph, IconBuilder, IconItem, ImageId, Lay, Point, Rect, Rgba, Ribbon, Run, Scene, StrokeStyle,
    Transform,
};

/// 색이 흐르는 방향.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Axis {
    /// 왼쪽에서 오른쪽
    Across,
    /// 위에서 아래
    Down,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TextStyle {
    pub size: f32,
    pub color: Rgba,
    pub under: Option<Under>,
}

/// 지금 자리·투명도를 들고 [`Scene`]에 그릴 것을 담는다.
pub struct Painter<'a> {
    scene: &'a mut Scene,
    to: Transform,
    lay: Option<Lay>,
    alpha: f32,
    thin: f32,
    hollow: bool,
}

impl<'a> Painter<'a> {
    pub fn new(scene: &'a mut Scene) -> Self {
        let to = scene.enlarged.then_inside(scene.base);
        Self { scene, to, lay: None, alpha: 1.0, thin: 0.0, hollow: false }
    }

    fn inner(&mut self) -> Painter<'_> {
        let Self { to, lay, alpha, thin, hollow, .. } = *self;
        Painter { scene: self.scene, to, lay, alpha, thin, hollow }
    }

    /// 안에서 그리는 것 전체를 옮기고 키운다.
    pub fn transformed(&mut self, transform: Transform) -> Painter<'_> {
        let to = self.to.then_inside(transform);
        Painter { to, ..self.inner() }
    }

    /// 안에서 그리는 것 전체를 옅게 한다.
    pub fn faded(&mut self, k: f32) -> Painter<'_> {
        let alpha = self.alpha * k.clamp(0.0, 1.0);
        Painter { alpha, ..self.inner() }
    }

    /// 안에서 그리는 띠를 글자 자리에서 `strength`만큼 덜어낸다. `hollow`면 앞차 박스 안도 비운다.
    pub fn thinned(&mut self, strength: f32, hollow: bool) -> Painter<'_> {
        Painter { thin: strength, hollow, ..self.inner() }
    }

    /// 안에서 그리는 것을 길 위에 눕힌다. 글자, 작은 그림, 띠와 선만 눕힐 수 있다.
    pub fn laid(&mut self, lay: Lay) -> Painter<'_> {
        debug_assert!(self.lay.is_none(), "눕힌 판 안에 또 눕힐 수 없다");
        let lay = Some(lay.inside(self.to));
        Painter { to: Transform::default(), lay, ..self.inner() }
    }

    fn place(&self) -> Place {
        Place { to: self.to, lay: self.lay }
    }

    /// 지금 자리와 배율. 화면을 통째로 키운 것은 빼고 본다.
    pub fn transform(&self) -> Transform {
        let k = self.scene.enlarged.scale;
        Transform { scale: self.to.scale / k, dx: self.to.dx / k, dy: self.to.dy / k }
    }

    pub fn set_camera(&mut self, view: CameraView) {
        let to = self.to;
        self.scene.camera = Some(CameraView { rect: to.rect(view.rect), clip: to.rect(view.clip), ..view });
    }

    /// 다음 항목부터 이 안에만 그린다.
    pub fn clip(&mut self, rect: Option<Rect>) {
        let rect = rect.map(|r| self.to.rect(r));
        self.scene.items.push(Item::Clip(rect));
    }

    // 도형

    fn shape(&mut self, rect: Rect, radius: f32, color: Rgba, style: ShapeStyle) {
        debug_assert!(self.lay.is_none(), "도형은 눕힐 수 없다");
        let color = color.faded(self.alpha);
        if color.a <= 0.0 || rect.w <= 0.0 || rect.h <= 0.0 {
            return;
        }
        let radius = radius.min(rect.w / 2.0).min(rect.h / 2.0).max(0.0) * self.to.scale;
        self.scene.items.push(Item::Shape(ShapeItem { rect: self.to.rect(rect), radius, color, style }));
    }

    pub fn fill_rounded(&mut self, rect: Rect, radius: f32, color: Rgba) {
        self.shape(rect, radius, color, ShapeStyle::Fill);
    }

    pub fn fill_rect(&mut self, rect: Rect, color: Rgba) {
        self.shape(rect, 0.0, color, ShapeStyle::Fill);
    }

    pub fn stroke_rounded(&mut self, rect: Rect, radius: f32, width: f32, color: Rgba) {
        let width = width * self.to.scale;
        self.shape(rect, radius, color, ShapeStyle::Stroke { width });
    }

    pub fn fill_circle(&mut self, center: Point, radius: f32, color: Rgba) {
        self.shape(circle(center, radius), radius, color, ShapeStyle::Fill);
    }

    pub fn stroke_circle(&mut self, center: Point, radius: f32, width: f32, color: Rgba) {
        self.stroke_rounded(circle(center, radius), radius, width, color);
    }

    /// 도형 아래에 까는 흐린 그림자. `blur`는 canvas 의 shadowBlur 와 같은 값이다.
    pub fn soft_shadow(&mut self, rect: Rect, radius: f32, shift_y: f32, blur: f32, color: Rgba) {
        let sigma = blur / 2.0 * self.to.scale;
        let rect = Rect { y: rect.y + shift_y, ..rect };
        self.shape(rect, radius, color, ShapeStyle::Soft { sigma });
    }

    /// 화면의 모든 빛이 이 한 가지 모양을 쓴다.
    pub fn glow(&mut self, center: Point, radius_x: f32, radius_y: f32, color: Rgba, strength: f32) {
        debug_assert!(self.lay.is_none(), "빛은 눕힐 수 없다");
        let strength = strength * self.alpha;
        if strength < 0.004 {
            return;
        }
        let scale = self.to.scale;
        self.scene.items.push(Item::Glow(Glow {
            center: self.to.point(center),
            radius_x: radius_x * scale,
            radius_y: radius_y * scale,
            color: color.alpha(strength.min(1.0)),
        }));
    }

    // 띠

    /// 줄마다, 폭 안 자리마다 색이 다른 띠. 색을 묻는 자리는 옮기기 전 좌표다.
    pub fn ribbon(&mut self, ribbon: Ribbon<'_>, color: impl Fn(At) -> Rgba) {
        let first = self.scene.indices.len() as u32;
        self.scene.mesh_ribbon(ribbon, self.place(), self.alpha, color);
        self.push_mesh(first);
    }

    /// 폭 안에서 색이 바뀌지 않는 띠. 색을 줄마다 한 번만 묻는다.
    pub fn even_ribbon(&mut self, ribbon: Ribbon<'_>, color: impl Fn(usize) -> Rgba) {
        let first = self.scene.indices.len() as u32;
        self.scene.mesh_even_ribbon(ribbon, self.place(), self.alpha, color);
        self.push_mesh(first);
    }

    /// `first`부터 새로 담긴 삼각형을 그린다.
    fn push_mesh(&mut self, first: u32) {
        let end = self.scene.indices.len() as u32;
        if end == first {
            return;
        }
        // 이어서 그린 띠는 한 덩어리로 묶어 그리기 호출을 줄인다.
        if let Some(Item::Mesh(last)) = self.scene.items.last_mut()
            && last.indices.end == first
            && last.thin == self.thin
            && last.hollow == self.hollow
        {
            last.indices.end = end;
            return;
        }
        self.scene.items.push(Item::Mesh(MeshItem {
            indices: first..end,
            thin: self.thin,
            hollow: self.hollow,
        }));
    }

    /// 꺾은선. 색을 묻는 자리는 선의 가운데다.
    pub fn stroke(&mut self, points: &[Point], style: StrokeStyle, color: impl Fn(Point) -> Rgba) {
        let rows = stroke_rows(points, style);
        let ribbon = Ribbon::new(&rows);
        let ribbon = match style.closed {
            true => ribbon.closed(),
            false => ribbon,
        };
        self.even_ribbon(ribbon, |row| color(rows[row][0].mix(rows[row][1], 0.5)));
    }

    /// 색이 한 방향으로 흐르는 네모. `stops`는 자리(0 ~ 1)와 색이다.
    pub fn fade_rect(&mut self, rect: Rect, axis: Axis, stops: &[(f32, Rgba)]) {
        let rows: arrayvec::ArrayVec<[Point; 2], 16> = stops
            .iter()
            .take(16)
            .map(|(k, _)| match axis {
                Axis::Down => {
                    let y = rect.y + rect.h * k;
                    [Point::new(rect.x, y), Point::new(rect.right(), y)]
                }
                Axis::Across => {
                    let x = rect.x + rect.w * k;
                    [Point::new(x, rect.y), Point::new(x, rect.bottom())]
                }
            })
            .collect();
        self.even_ribbon(Ribbon::new(&rows).sides(false, false).ends(false, false), |row| stops[row].1);
    }

    // 글자와 그림

    fn scaled_under(&self, under: Option<Under>) -> Option<Under> {
        let k = self.to.scale * self.lay.map_or(1.0, |lay| lay.scale());
        under.map(|u| Under {
            outline: u.outline * k,
            outline_alpha: u.outline_alpha * self.alpha,
            shadow_alpha: u.shadow_alpha * self.alpha,
            shadow_shift: u.shadow_shift * k,
            shadow_sigma: u.shadow_sigma * k,
            ..u
        })
    }

    /// 같은 모양새의 글자들. `put`에서 문장마다 왼쪽 끝과 기준선을 준다.
    pub fn text(&mut self, weight: u16, style: &TextStyle, put: impl FnOnce(&mut dyn FnMut(&Run, Point))) {
        if self.alpha <= 0.0 {
            return;
        }
        let first = self.scene.glyphs.len() as u32;
        let (to, size) = (self.to, style.size * self.to.scale);
        let glyphs = &mut self.scene.glyphs;
        put(&mut |run, at| {
            let at = to.point(at);
            glyphs.extend(run.glyphs.iter().map(|glyph| Glyph {
                font: glyph.font,
                id: glyph.id,
                x: at.x + glyph.x * size,
                y: at.y + glyph.y * size,
            }));
        });
        let end = self.scene.glyphs.len() as u32;
        if end == first {
            return;
        }
        self.scene.items.push(Item::Text(TextItem {
            glyphs: first..end,
            size,
            weight,
            color: style.color.faded(self.alpha),
            under: self.scaled_under(style.under),
            lay: self.lay,
        }));
    }

    /// 선과 면으로 된 작은 그림. `origin`이 그림의 (0, 0) 이다.
    pub fn icon(
        &mut self,
        origin: Point,
        color: Rgba,
        under: Option<Under>,
        trace: impl FnOnce(&mut IconBuilder<'_>),
    ) {
        let first = self.scene.icon_parts.len() as u32;
        let mut builder = IconBuilder {
            scale: self.to.scale,
            ops: &mut self.scene.icon_ops,
            parts: &mut self.scene.icon_parts,
        };
        trace(&mut builder);
        self.scene.items.push(Item::Icon(IconItem {
            parts: first..self.scene.icon_parts.len() as u32,
            origin: self.to.point(origin),
            color: color.faded(self.alpha),
            under: self.scaled_under(under),
            lay: self.lay,
        }));
    }

    pub fn image(&mut self, image: ImageId, center: Point, width: f32, height: f32) -> ImagePainter<'_, 'a> {
        debug_assert!(self.lay.is_none(), "그림 파일은 눕힐 수 없다");
        let item = ImageItem {
            image,
            center: self.to.point(center),
            width: width * self.to.scale,
            height: height * self.to.scale,
            rotation: 0.0,
            alpha: self.alpha,
            tint: None,
            blur: None,
        };
        ImagePainter { painter: self, item }
    }

    /// 도로 그림을 덜어낼 자리를 정한다. 자리에는 지금 배율이 적용되고 `sigma`와 `radius`는 화면 px 이다.
    pub fn set_thin_areas(&mut self, areas: impl IntoIterator<Item = Rect>, sigma: f32, radius: f32) {
        let (to, k) = (self.to, self.scene.enlarged.scale);
        let thin = &mut self.scene.thin;
        thin.areas.clear();
        for area in areas {
            if thin.areas.try_push(to.rect(area)).is_err() {
                break;
            }
        }
        thin.sigma = sigma * k;
        thin.radius = radius * k;
    }

    /// 앞차 박스 안을 비운다. 지금 배율이 적용된다.
    pub fn set_hole(&mut self, rect: Rect, radius: f32, strength: f32) {
        self.scene.thin.hole = Some(RoundRect { rect: self.to.rect(rect), radius: radius * self.to.scale });
        self.scene.thin.hole_strength = strength;
    }
}

/// 그림 한 장의 모양새를 정하고 [`draw`](Self::draw)로 담는다.
#[must_use]
pub struct ImagePainter<'p, 'a> {
    painter: &'p mut Painter<'a>,
    item: ImageItem,
}

impl ImagePainter<'_, '_> {
    pub fn rotated(mut self, radians: f32) -> Self {
        self.item.rotation = radians;
        self
    }

    pub fn faded(mut self, k: f32) -> Self {
        self.item.alpha *= k;
        self
    }

    pub fn tinted(mut self, color: Rgba) -> Self {
        self.item.tint = Some(color);
        self
    }

    /// 그림 대신 그 모양의 흐린 그림자를 그린다. `blur`는 canvas 의 shadowBlur 와 같은 값이다.
    pub fn shadow(mut self, color: Rgba, blur: f32) -> Self {
        self.item.tint = Some(color);
        self.item.blur = Some(blur / 2.0 * self.painter.to.scale);
        self
    }

    pub fn draw(self) {
        if self.item.alpha > 0.0 {
            self.painter.scene.items.push(Item::Image(self.item));
        }
    }
}

fn circle(center: Point, radius: f32) -> Rect {
    Rect::new(center.x - radius, center.y - radius, radius * 2.0, radius * 2.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    const WHITE: Rgba = Rgba::hex(0xffffff);

    #[test]
    fn neighbouring_ribbons_share_one_item() {
        let mut scene = Scene::default();
        let mut p = Painter::new(&mut scene);
        for y in [0.0, 20.0] {
            p.stroke(&[Point::new(0.0, y), Point::new(50.0, y)], StrokeStyle::round(4.0), |_| WHITE);
        }
        p.thinned(0.5, false).stroke(
            &[Point::new(0.0, 9.0), Point::new(5.0, 9.0)],
            StrokeStyle::round(4.0),
            |_| WHITE,
        );
        assert_eq!(scene.items.len(), 2);
    }

    #[test]
    fn fading_reaches_nested_items() {
        let mut scene = Scene::default();
        let mut p = Painter::new(&mut scene);
        p.faded(0.5).faded(0.5).fill_circle(Point::default(), 4.0, WHITE);
        let Item::Shape(shape) = &scene.items[0] else { panic!("shape expected") };
        assert_eq!(shape.color.a, 0.25);
    }

    #[test]
    fn a_laid_line_follows_the_board() {
        let lay = Lay { middle: 100.0, top: 40.0, depth: 100.0, height: 50.0, far: 0.5, near: 1.0 };
        let mut scene = Scene::default();
        let rows = [0.0, 100.0].map(|y| [Point::new(20.0, y), Point::new(40.0, y)]);
        let ribbon = Ribbon::new(&rows).sides(false, false).ends(false, false);
        Painter::new(&mut scene).laid(lay).even_ribbon(ribbon, |_| WHITE);
        let at: Vec<_> = scene.vertices.iter().map(|v| (v.x, v.y)).collect();
        assert_eq!(at, [(110.0, 40.0), (120.0, 40.0), (120.0, 90.0), (140.0, 90.0)]);
    }
}
