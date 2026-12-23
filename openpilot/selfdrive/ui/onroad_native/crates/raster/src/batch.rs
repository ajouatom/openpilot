//! 칠할 네모와 그 순서.

use core::ops::Range;

use bytemuck::{Pod, Zeroable};
use scene::Rect;

/// 네모를 칠하는 방법. 방법마다 셰이더가 따로 있어 방법이 바뀔 때마다 그리기 호출이 하나 는다.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Paint {
    Shape,
    Glow,
    Cover,
    Under,
    Picture,
}

/// 한 방법 안에서 갈리는 종류. 숫자는 셰이더와 같다.
pub(crate) mod kind {
    // Paint::Shape
    pub const FILL: f32 = 0.0;
    pub const STROKE: f32 = 1.0;
    pub const SOFT: f32 = 2.0;
    // Paint::Picture
    pub const PICTURE: f32 = 0.0;
    pub const TINT: f32 = 1.0;
}

/// 화면에 놓을 네모 하나. `source`부터는 칠하는 방법마다 뜻이 다르다.
///
/// | | `source` | `under` | `extra` |
/// |---|---|---|---|
/// | Shape | 모서리 반지름, 선 폭 또는 흐림, 가장자리 여유 | | 종류 |
/// | Glow | 반지름 x, y | | |
/// | Cover | 판에서의 자리 x, y | | 굵힘 |
/// | Under | 판에서의 자리 x, y, 그림자가 끝나는 자리 x, y | 외곽선 두께, 외곽선 진하기, 그림자 진하기, 그림자 흐림 | 거리 한계, 그림자 옮김 x, y |
/// | Picture | 판에서의 자리 x, y, w, h | | 종류, 돌린 각도 |
#[derive(Clone, Copy, Debug, Default, PartialEq, Pod, Zeroable)]
#[repr(C)]
pub(crate) struct Instance {
    /// 칠할 범위 x, y, w, h
    pub rect: [f32; 4],
    /// 투명도를 곱하지 않은 색
    pub color: [f32; 4],
    pub source: [f32; 4],
    pub under: [f32; 4],
    pub extra: [f32; 4],
}

#[derive(Clone, Debug, PartialEq)]
pub(crate) enum Step {
    Mesh { indices: Range<u32>, thin: f32, hollow: bool },
    Quads { paint: Paint, range: Range<u32> },
    Clip(Option<Rect>),
}

/// 글 한 줄처럼 한 가지 방법으로 이어 칠하는 네모들.
struct Run {
    paint: Paint,
    /// 네모를 모두 담는 자리
    area: Edges,
    range: Range<usize>,
    group: usize,
}

/// 네모의 네 변. 묶음끼리 모두 견주므로 폭 대신 끝을 들고 있는다.
#[derive(Clone, Copy)]
struct Edges {
    left: f32,
    top: f32,
    right: f32,
    bottom: f32,
}

impl Edges {
    /// 아무것도 담지 않아 무엇과도 겹치지 않는다.
    const NONE: Self = Self { left: f32::MAX, top: f32::MAX, right: f32::MIN, bottom: f32::MIN };

    fn add(&mut self, rect: Rect) {
        self.left = self.left.min(rect.x);
        self.top = self.top.min(rect.y);
        self.right = self.right.max(rect.right());
        self.bottom = self.bottom.max(rect.bottom());
    }

    fn overlaps(&self, other: &Self) -> bool {
        self.left < other.right
            && self.right > other.left
            && self.top < other.bottom
            && self.bottom > other.top
    }

    fn contains(&self, inner: &Self) -> bool {
        self.left <= inner.left
            && self.top <= inner.top
            && self.right >= inner.right
            && self.bottom >= inner.bottom
    }
}

/// 겹치지 않는 것끼리 차례를 바꿔, 같은 방법으로 칠하는 것을 한 번에 그리게 모은다.
#[derive(Default)]
pub(crate) struct Batch {
    instances: Vec<Instance>,
    runs: Vec<Run>,
    groups: Vec<Paint>,
}

impl Batch {
    pub fn clear(&mut self) {
        self.instances.clear();
        self.runs.clear();
        self.groups.clear();
    }

    /// 다음에 넣는 네모들을 새 묶음으로 본다.
    pub fn begin(&mut self, paint: Paint) {
        let at = self.instances.len();
        self.runs.push(Run { paint, area: Edges::NONE, range: at..at, group: 0 });
    }

    /// `area`는 네모가 칠하는 자리를 모두 담아야 한다.
    pub fn push(&mut self, area: Rect, instance: Instance) {
        let Some(run) = self.runs.last_mut() else { return };
        self.instances.push(instance);
        run.range.end = self.instances.len();
        run.area.add(area);
    }

    /// 모은 것을 그릴 순서로 옮기고 비운다. 겹친 것은 넣은 순서대로 쌓인다.
    pub fn finish(&mut self, instances: &mut Vec<Instance>, steps: &mut Vec<Step>) {
        for at in 0..self.runs.len() {
            let (before, rest) = self.runs.split_at_mut(at);
            let run = &mut rest[0];
            if run.range.is_empty() {
                continue;
            }
            let after = |b: &Run| b.group + usize::from(b.paint != run.paint);
            let first = match before.last() {
                // 외곽선에 이어 그리는 글자처럼 바로 앞의 자리 안에 들면, 앞의 것이 이미 다 견주어 보았다.
                Some(last) if last.area.contains(&run.area) => after(last),
                _ => {
                    let covered = before.iter().filter(|b| b.area.overlaps(&run.area));
                    covered.map(after).max().unwrap_or(0)
                }
            };
            let same = (first..self.groups.len()).find(|group| self.groups[*group] == run.paint);
            run.group = same.unwrap_or_else(|| {
                self.groups.push(run.paint);
                self.groups.len() - 1
            });
        }
        for (group, paint) in self.groups.iter().enumerate() {
            let first = instances.len() as u32;
            for run in self.runs.iter().filter(|run| run.group == group) {
                instances.extend_from_slice(&self.instances[run.range.clone()]);
            }
            steps.push(Step::Quads { paint: *paint, range: first..instances.len() as u32 });
        }
        self.clear();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 묶음마다 방법과 왼쪽 끝을 주면, 그리는 순서대로 방법과 왼쪽 끝들을 돌려준다. 폭은 10 이다.
    fn order(runs: &[(Paint, f32)]) -> Vec<(Paint, Vec<f32>)> {
        let mut batch = Batch::default();
        for &(paint, x) in runs {
            batch.begin(paint);
            let instance = Instance { rect: [x, 0.0, 10.0, 10.0], ..Instance::default() };
            batch.push(Rect::new(x, 0.0, 10.0, 10.0), instance);
        }
        let (mut instances, mut steps) = (Vec::new(), Vec::new());
        batch.finish(&mut instances, &mut steps);
        let lefts = |range: &Range<u32>| {
            instances[range.start as usize..range.end as usize].iter().map(|i| i.rect[0]).collect()
        };
        let step = |step: &Step| match step {
            Step::Quads { paint, range } => (*paint, lefts(range)),
            other => panic!("{other:?}"),
        };
        steps.iter().map(step).collect()
    }

    #[test]
    fn texts_apart_are_painted_together() {
        use Paint::{Cover, Under};
        let runs = [(Under, 0.0), (Cover, 0.0), (Under, 20.0), (Cover, 20.0)];
        assert_eq!(order(&runs), [(Under, vec![0.0, 20.0]), (Cover, vec![0.0, 20.0])]);
    }

    #[test]
    fn whatever_overlaps_keeps_its_order() {
        use Paint::{Cover, Glow, Under};
        // 둘째 글의 외곽선은 첫 글 위에, 마지막 외곽선은 빛 위에 얹힌다.
        let runs = [(Under, 0.0), (Cover, 0.0), (Under, 5.0), (Glow, 40.0), (Under, 40.0), (Cover, 90.0)];
        let expected = [
            (Under, vec![0.0]),
            (Cover, vec![0.0, 90.0]),
            (Under, vec![5.0]),
            (Glow, vec![40.0]),
            (Under, vec![40.0]),
        ];
        assert_eq!(order(&runs), expected);
    }
}
