use scene::{Cap, Fonts, IconPart, PathOp, Slant};
use swash::scale::image::{Content, Image};
use swash::scale::{Render, ScaleContext, Source};
use swash::zeno::{self, Command, Fill, Join, Mask, PathData, Stroke, Vector};

use crate::distance::{self, Coverage, Distance};

/// 구운 그림 한 장. 칸마다 칠해진 정도와 경계까지의 거리 두 값이다.
#[derive(Clone, Debug, Default, PartialEq)]
pub(crate) struct Sprite {
    /// 원점에서 왼쪽 위 모서리까지(px, 아래가 양수)
    pub left: i32,
    pub top: i32,
    pub width: usize,
    pub height: usize,
    /// 거리로 담을 수 있는 가장 먼 px
    pub spread: f32,
    pub texels: Vec<[u8; 2]>,
}

/// 거리 0 이 놓이는 자리. 셰이더와 [`Sprite::decode`]가 같은 값을 쓴다.
pub(crate) const INSIDE: f32 = 1.0;

impl Sprite {
    /// 외곽선과 그림자가 닿는 만큼 가장자리를 두른다.
    fn new(field: &mut Distance, coverage: Coverage<'_>, left: i32, top: i32, spread: f32) -> Self {
        let Coverage { cells, width, height } = coverage;
        if width == 0 || height == 0 {
            return Self::default();
        }
        debug_assert!(spread <= distance::FARTHEST);
        let pad = spread.ceil() as usize;
        let texels = match spread > 0.0 {
            true => field.texels(coverage, spread),
            false => cells.iter().map(|c| [*c, 255]).collect(),
        };
        Self {
            left: left - pad as i32,
            top: top - pad as i32,
            width: width + pad * 2,
            height: height + pad * 2,
            spread,
            texels,
        }
    }

    /// 담아 둔 거리 값을 px 로.
    pub fn decode(value: f32, spread: f32) -> f32 {
        value * (spread + INSIDE) - INSIDE
    }
}

/// 글자 하나의 모양.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Letter {
    pub face: u8,
    pub id: u16,
    pub size: f32,
    pub weight: u16,
}

pub(crate) struct Baker {
    context: ScaleContext,
    distance: Distance,
    /// 굽는 동안의 칠해진 정도. 글자마다 다시 잡지 않게 들고 있는다
    image: Image,
    commands: Vec<Command>,
}

impl Baker {
    pub fn new() -> Self {
        Self {
            context: ScaleContext::new(),
            distance: Distance::new(),
            image: Image::new(),
            commands: Vec::new(),
        }
    }

    pub fn glyph(&mut self, fonts: &Fonts, letter: Letter, slant: Option<Slant>, spread: f32) -> Sprite {
        if let Some(slant) = slant {
            return self.laid_glyph(fonts, letter, slant, spread);
        }
        let Letter { face, id, size, weight } = letter;
        let Self { context, image, .. } = self;
        image.clear();
        let drawn = fonts.with_face(face, |font| {
            let mut scaler = context.builder(font).size(size).variations(&[("wght", weight as f32)]).build();
            Render::new(&[Source::Outline]).format(zeno::Format::Alpha).render_into(&mut scaler, id, image)
        });
        if !drawn || image.content != Content::Mask {
            return Sprite::default();
        }
        let at = image.placement;
        let (width, height) = (at.width as usize, at.height as usize);
        let coverage = Coverage { cells: &image.data, width, height };
        Sprite::new(&mut self.distance, coverage, at.left, -at.top, spread)
    }

    /// 윤곽을 기울인 뒤에 칠한다. 구운 그림을 늘이고 줄이는 것보다 또렷하다.
    fn laid_glyph(&mut self, fonts: &Fonts, letter: Letter, slant: Slant, spread: f32) -> Sprite {
        let Letter { face, id, size, weight } = letter;
        let context = &mut self.context;
        let outline = fonts.with_face(face, |font| {
            let mut scaler = context.builder(font).size(size).variations(&[("wght", weight as f32)]).build();
            scaler.scale_outline(id)
        });
        let Some(outline) = outline else { return Sprite::default() };
        self.commands.clear();
        // 글꼴은 위쪽이 양수다.
        let put = |p: Vector| tilt(slant, Vector::new(p.x, -p.y));
        self.commands.extend(outline.path().commands().map(|command| moved(command, put)));
        let (cells, at) = Mask::new(&self.commands[..]).render();
        let coverage = Coverage { cells: &cells, width: at.width as usize, height: at.height as usize };
        Sprite::new(&mut self.distance, coverage, at.left, at.top, spread)
    }

    /// 그림을 이루는 선과 면을 겹쳐 한 장으로 굽는다.
    pub fn icon(&mut self, parts: &[IconPart], ops: &[PathOp], slant: Option<Slant>, spread: f32) -> Sprite {
        let layers: Vec<_> = parts
            .iter()
            .map(|part| self.icon_part(part, ops, slant))
            .filter(|(_, at)| at.width > 0 && at.height > 0)
            .collect();
        let edge = |pick: fn(&zeno::Placement) -> i32| layers.iter().map(move |(_, at)| pick(at));
        let (Some(left), Some(top), Some(right), Some(bottom)) = (
            edge(|at| at.left).min(),
            edge(|at| at.top).min(),
            edge(|at| at.left + at.width as i32).max(),
            edge(|at| at.top + at.height as i32).max(),
        ) else {
            return Sprite::default();
        };
        let (width, height) = ((right - left) as usize, (bottom - top) as usize);
        let mut coverage = vec![0u8; width * height];
        for (data, at) in &layers {
            let (x, y) = ((at.left - left) as usize, (at.top - top) as usize);
            for (row, source) in data.chunks_exact(at.width as usize).enumerate() {
                let target = &mut coverage[(y + row) * width + x..][..at.width as usize];
                for (to, from) in target.iter_mut().zip(source) {
                    *to = (*to).max(*from);
                }
            }
        }
        let coverage = Coverage { cells: &coverage, width, height };
        Sprite::new(&mut self.distance, coverage, left, top, spread)
    }

    fn icon_part(
        &mut self,
        part: &IconPart,
        ops: &[PathOp],
        slant: Option<Slant>,
    ) -> (Vec<u8>, zeno::Placement) {
        self.commands.clear();
        let at = |p: scene::Point| Vector::new(p.x, p.y);
        self.commands.extend(ops[part.ops.start as usize..part.ops.end as usize].iter().map(
            |op| match *op {
                PathOp::Move(p) => Command::MoveTo(at(p)),
                PathOp::Line(p) => Command::LineTo(at(p)),
                PathOp::Quad(c, p) => Command::QuadTo(at(c), at(p)),
                PathOp::Cubic(a, b, p) => Command::CurveTo(at(a), at(b), at(p)),
                PathOp::Close => Command::Close,
            },
        ));
        let mut stroke = part.stroke.map(|(width, cap)| {
            let cap = if cap == Cap::Round { zeno::Cap::Round } else { zeno::Cap::Butt };
            *Stroke::new(width).cap(cap).join(Join::Round)
        });
        if let Some(slant) = slant {
            // 선은 굵기까지 함께 눕도록 먼저 면으로 바꾼다.
            if let Some(stroke) = stroke.take() {
                let mut outline = Vec::new();
                zeno::apply(&self.commands[..], stroke, None, &mut outline);
                self.commands = outline;
            }
            for command in &mut self.commands {
                *command = moved(*command, |p| tilt(slant, p));
            }
        }
        let mut mask = Mask::new(&self.commands[..]);
        match stroke {
            Some(stroke) => mask.style(stroke),
            None => mask.style(Fill::NonZero),
        };
        mask.render()
    }
}

fn tilt(slant: Slant, p: Vector) -> Vector {
    let p = slant.point(scene::Point::new(p.x, p.y));
    Vector::new(p.x, p.y)
}

/// 윤곽의 점마다 `to`를 적용한다.
fn moved(command: Command, to: impl Fn(Vector) -> Vector) -> Command {
    match command {
        Command::MoveTo(p) => Command::MoveTo(to(p)),
        Command::LineTo(p) => Command::LineTo(to(p)),
        Command::QuadTo(c, p) => Command::QuadTo(to(c), to(p)),
        Command::CurveTo(a, b, p) => Command::CurveTo(to(a), to(b), to(p)),
        Command::Close => Command::Close,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use scene::{Painter, Point, Rgba, Scene};

    fn icon(trace: impl FnOnce(&mut scene::IconBuilder<'_>)) -> Sprite {
        let mut scene = Scene::default();
        Painter::new(&mut scene).icon(Point::default(), Rgba::hex(0), None, trace);
        Baker::new().icon(&scene.icon_parts, &scene.icon_ops, None, 6.0)
    }

    fn painted(sprite: &Sprite) -> f32 {
        sprite.texels.iter().map(|t| t[0] as f32 / 255.0).sum()
    }

    #[test]
    fn overlapping_parts_are_painted_once() {
        let one = icon(|i| i.fill(|p| p.circle(0.0, 0.0, 10.0)));
        let two = icon(|i| {
            i.fill(|p| p.circle(0.0, 0.0, 10.0));
            i.fill(|p| p.circle(0.0, 0.0, 10.0));
        });
        assert_eq!(painted(&one), painted(&two));
        assert!((painted(&one) - 314.16).abs() < 2.0);
    }

    /// 기울이지 않고 줄이기만 하는 모양.
    fn shrunk(wide: f32, flat: f32) -> Option<Slant> {
        Some(Slant { wide, taper: 0.0, lean: 0.0, flat })
    }

    #[test]
    fn a_laid_glyph_starts_from_the_same_outline() {
        let font = concat!(env!("CARGO_MANIFEST_DIR"), "/../../assets/fonts/PretendardVariable.ttf");
        let fonts = Fonts::new(std::fs::read(font).unwrap(), Vec::new()).unwrap();
        let glyph = fonts.shape("e", 900).glyphs[0];
        let letter = Letter { face: glyph.font, id: glyph.id, size: 78.0, weight: 900 };
        let bake = |slant| Baker::new().glyph(&fonts, letter, slant, 0.0);
        let (plain, same, half) = (bake(None), bake(shrunk(1.0, 1.0)), bake(shrunk(0.5, 0.5)));
        assert!((plain.left - same.left).abs() <= 1 && (plain.top - same.top).abs() <= 1);
        assert!((painted(&same) / painted(&plain) - 1.0).abs() < 0.02);
        assert!((painted(&half) / painted(&plain) - 0.25).abs() < 0.02);
    }

    #[test]
    fn a_laid_line_gets_thinner_too() {
        let mut scene = Scene::default();
        Painter::new(&mut scene).icon(Point::default(), Rgba::hex(0), None, |i| {
            i.stroke(20.0, Cap::Butt, |p| {
                p.move_to(-40.0, 0.0);
                p.line_to(40.0, 0.0);
            });
        });
        let laid = Baker::new().icon(&scene.icon_parts, &scene.icon_ops, shrunk(1.0, 0.5), 0.0);
        assert_eq!((laid.width, laid.height), (80, 10));
    }

    #[test]
    fn distance_grows_away_from_the_shape() {
        let dot = icon(|i| i.fill(|p| p.circle(0.0, 0.0, 10.0)));
        let at = |x: i32, y: i32| {
            let index = (y - dot.top) as usize * dot.width + (x - dot.left) as usize;
            Sprite::decode(dot.texels[index][1] as f32 / 255.0, dot.spread)
        };
        assert!(at(0, 0) < 0.0);
        assert!((at(13, 0) - 3.5).abs() < 0.3, "{}", at(13, 0));
    }
}
