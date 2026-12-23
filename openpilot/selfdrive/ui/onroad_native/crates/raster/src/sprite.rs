use scene::{Cap, Fonts, IconPart, PathOp};
use swash::scale::{Render, ScaleContext, Source, image::Content};
use swash::zeno::{self, Command, Fill, Join, Mask, Stroke};

use crate::distance;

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
    fn from_coverage(coverage: &[u8], left: i32, top: i32, width: usize, height: usize, spread: f32) -> Self {
        if width == 0 || height == 0 {
            return Self::default();
        }
        let pad = spread.ceil() as usize;
        let (w, h) = (width + pad * 2, height + pad * 2);
        let mut padded = vec![0u8; w * h];
        for (y, row) in coverage.chunks_exact(width).enumerate() {
            padded[(y + pad) * w + pad..][..width].copy_from_slice(row);
        }
        let range = spread + INSIDE;
        let texels = match spread > 0.0 {
            true => distance::from_coverage(&padded, w, h)
                .iter()
                .zip(&padded)
                .map(|(d, c)| [*c, (((d + INSIDE) / range).clamp(0.0, 1.0) * 255.0 + 0.5) as u8])
                .collect(),
            false => padded.iter().map(|c| [*c, 255]).collect(),
        };
        Self { left: left - pad as i32, top: top - pad as i32, width: w, height: h, spread, texels }
    }

    /// 담아 둔 거리 값을 px 로.
    pub fn decode(value: f32, spread: f32) -> f32 {
        value * (spread + INSIDE) - INSIDE
    }
}

pub(crate) struct Baker {
    context: ScaleContext,
    commands: Vec<Command>,
}

impl Baker {
    pub fn new() -> Self {
        Self { context: ScaleContext::new(), commands: Vec::new() }
    }

    pub fn glyph(&mut self, fonts: &Fonts, face: u8, id: u16, size: f32, weight: u16, spread: f32) -> Sprite {
        fonts.with_face(face, |font| {
            let mut scaler =
                self.context.builder(font).size(size).variations(&[("wght", weight as f32)]).build();
            let image = Render::new(&[Source::Outline]).format(zeno::Format::Alpha).render(&mut scaler, id);
            let Some(image) = image.filter(|image| image.content == Content::Mask) else {
                return Sprite::default();
            };
            let at = image.placement;
            Sprite::from_coverage(
                &image.data,
                at.left,
                -at.top,
                at.width as usize,
                at.height as usize,
                spread,
            )
        })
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
        Sprite::from_coverage(&coverage, left, top, width, height, spread)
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
