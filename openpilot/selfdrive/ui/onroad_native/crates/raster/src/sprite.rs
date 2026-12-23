use scene::{Cap, Fonts, IconPart, PathOp};
use swash::scale::image::{Content, Image};
use swash::scale::{Render, ScaleContext, Source};
use swash::zeno::{self, Command, Fill, Join, Mask, Stroke};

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

    pub fn glyph(&mut self, fonts: &Fonts, face: u8, id: u16, size: f32, weight: u16, spread: f32) -> Sprite {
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

    /// 그림을 이루는 선과 면을 겹쳐 한 장으로 굽는다.
    pub fn icon(&mut self, parts: &[IconPart], ops: &[PathOp], spread: f32) -> Sprite {
        let layers: Vec<_> = parts
            .iter()
            .map(|part| self.icon_part(part, ops))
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

    fn icon_part(&mut self, part: &IconPart, ops: &[PathOp]) -> (Vec<u8>, zeno::Placement) {
        self.commands.clear();
        let at = |p: scene::Point| zeno::Vector::new(p.x, p.y);
        self.commands.extend(ops[part.ops.start as usize..part.ops.end as usize].iter().map(
            |op| match *op {
                PathOp::Move(p) => Command::MoveTo(at(p)),
                PathOp::Line(p) => Command::LineTo(at(p)),
                PathOp::Quad(c, p) => Command::QuadTo(at(c), at(p)),
                PathOp::Cubic(a, b, p) => Command::CurveTo(at(a), at(b), at(p)),
                PathOp::Close => Command::Close,
            },
        ));
        let mut mask = Mask::new(&self.commands[..]);
        match part.stroke {
            Some((width, cap)) => {
                let cap = if cap == Cap::Round { zeno::Cap::Round } else { zeno::Cap::Butt };
                mask.style(*Stroke::new(width).cap(cap).join(Join::Round))
            }
            None => mask.style(Fill::NonZero),
        };
        mask.render()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use scene::{Painter, Point, Rgba, Scene};

    fn icon(trace: impl FnOnce(&mut scene::IconBuilder<'_>)) -> Sprite {
        let mut scene = Scene::default();
        Painter::new(&mut scene).icon(Point::default(), Rgba::hex(0), None, trace);
        Baker::new().icon(&scene.icon_parts, &scene.icon_ops, 6.0)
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
