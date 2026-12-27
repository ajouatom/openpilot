use core::f32::consts::FRAC_PI_2;
use core::ops::Range;

use crate::Point;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PathOp {
    Move(Point),
    Line(Point),
    Quad(Point, Point),
    Cubic(Point, Point, Point),
    Close,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Cap {
    Butt,
    Round,
}

/// 그림을 이루는 선이나 면 하나.
#[derive(Clone, Debug, PartialEq)]
pub struct IconPart {
    pub ops: Range<u32>,
    /// 있으면 선이고 모서리는 늘 둥글다. 없으면 면이다
    pub stroke: Option<(f32, Cap)>,
}

/// 그림의 윤곽을 적는다. 좌표는 그림 원점 기준이다.
pub struct IconBuilder<'a> {
    pub(crate) scale: f32,
    pub(crate) ops: &'a mut Vec<PathOp>,
    pub(crate) parts: &'a mut Vec<IconPart>,
}

impl IconBuilder<'_> {
    pub fn fill(&mut self, trace: impl FnOnce(&mut Self)) {
        self.part(None, trace);
    }

    pub fn stroke(&mut self, width: f32, cap: Cap, trace: impl FnOnce(&mut Self)) {
        self.part(Some((width * self.scale, cap)), trace);
    }

    fn part(&mut self, stroke: Option<(f32, Cap)>, trace: impl FnOnce(&mut Self)) {
        let first = self.ops.len() as u32;
        trace(self);
        self.parts.push(IconPart { ops: first..self.ops.len() as u32, stroke });
    }

    fn at(&self, x: f32, y: f32) -> Point {
        Point::new(x * self.scale, y * self.scale)
    }

    pub fn move_to(&mut self, x: f32, y: f32) {
        self.ops.push(PathOp::Move(self.at(x, y)));
    }

    pub fn line_to(&mut self, x: f32, y: f32) {
        self.ops.push(PathOp::Line(self.at(x, y)));
    }

    pub fn quad_to(&mut self, cx: f32, cy: f32, x: f32, y: f32) {
        self.ops.push(PathOp::Quad(self.at(cx, cy), self.at(x, y)));
    }

    pub fn close(&mut self) {
        self.ops.push(PathOp::Close);
    }

    /// 원호. 각도는 라디안이고 화면에서 시계 방향이 양수다. 앞에 점이 있으면 선으로 잇는다.
    pub fn arc(&mut self, cx: f32, cy: f32, radius: f32, from: f32, sweep: f32) {
        let on = |angle: f32| (cx + radius * angle.cos(), cy + radius * angle.sin());
        let start = on(from);
        let fresh = !matches!(
            self.ops.last(),
            Some(PathOp::Move(_) | PathOp::Line(_) | PathOp::Quad(..) | PathOp::Cubic(..))
        ) || self.starts_part();
        if fresh {
            self.move_to(start.0, start.1);
        } else {
            self.line_to(start.0, start.1);
        }
        let steps = (sweep.abs() / FRAC_PI_2).ceil().max(1.0);
        let step = sweep / steps;
        let handle = 4.0 / 3.0 * (step / 4.0).tan() * radius;
        for i in 0..steps as usize {
            let (a, b) = (from + step * i as f32, from + step * (i + 1) as f32);
            let (ax, ay) = on(a);
            let (bx, by) = on(b);
            self.ops.push(PathOp::Cubic(
                self.at(ax - handle * a.sin(), ay + handle * a.cos()),
                self.at(bx + handle * b.sin(), by - handle * b.cos()),
                self.at(bx, by),
            ));
        }
    }

    pub fn circle(&mut self, cx: f32, cy: f32, radius: f32) {
        self.arc(cx, cy, radius, 0.0, FRAC_PI_2 * 4.0);
        self.close();
    }

    fn starts_part(&self) -> bool {
        self.parts.last().map_or(0, |part| part.ops.end) as usize == self.ops.len()
    }
}
