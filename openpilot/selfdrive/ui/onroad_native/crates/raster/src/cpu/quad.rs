use super::{Bounds, Canvas, Sheet, blend};
use crate::batch::{Instance, Paint, kind};
use crate::math::{bolder, cover, glow, rounded_distance, soft};
use crate::sprite::Sprite;

pub(super) fn draw(
    paint: Paint,
    quad: &Instance,
    sprites: &Sheet<[u8; 2]>,
    pictures: &Sheet<[u8; 4]>,
    bounds: Bounds,
    canvas: &mut Canvas,
) {
    let [x, y, w, h] = quad.rect;
    let half = [w / 2.0, h / 2.0];
    let turn = if paint == Paint::Picture { quad.extra[1] } else { 0.0 };
    // 돌린 그림은 어느 쪽으로든 대각선 안에 있다.
    let reach = if turn != 0.0 { [half[0].hypot(half[1]); 2] } else { half };
    let center = [x + half[0], y + half[1]];
    let range = |axis: usize, low: i32, high: i32| {
        let from = (center[axis] - reach[axis] - 0.5).ceil() as i32;
        let to = (center[axis] + reach[axis] - 0.5).ceil() as i32;
        from.max(low)..to.min(high)
    };
    let (columns, rows) = (range(0, bounds.left, bounds.right), range(1, bounds.top, bounds.bottom));
    let (sin, cos) = turn.sin_cos();
    let [r, g, b, a] = quad.color;
    for py in rows {
        let row = canvas.row(py as usize);
        for px in columns.clone() {
            let arm = [px as f32 + 0.5 - center[0], py as f32 + 0.5 - center[1]];
            let local = match turn != 0.0 {
                true => [arm[0] * cos + arm[1] * sin + half[0], arm[1] * cos - arm[0] * sin + half[1]],
                false => [arm[0] + half[0], arm[1] + half[1]],
            };
            let alpha = match paint {
                Paint::Shape => shape(quad, arm, half),
                Paint::Glow => {
                    let u = [arm[0] / quad.source[0], arm[1] / quad.source[1]];
                    glow(u[0] * u[0] + u[1] * u[1])
                }
                Paint::Cover => bolder(texel(quad, sprites, local)[0], quad.extra[0]),
                Paint::Under => under(quad, sprites, local),
                Paint::Picture => {
                    let Some(texel) = picture(quad, pictures, local, turn != 0.0) else { continue };
                    if quad.extra[0] == kind::PICTURE {
                        blend(&mut row[px as usize], texel.map(|v| v * a));
                        continue;
                    }
                    texel[3]
                }
            };
            let alpha = alpha * a;
            if alpha > 0.0 {
                blend(&mut row[px as usize], [r * alpha, g * alpha, b * alpha, alpha]);
            }
        }
    }
}

fn shape(quad: &Instance, arm: [f32; 2], half: [f32; 2]) -> f32 {
    let [radius, amount, reach, _] = quad.source;
    let d = rounded_distance(arm, [half[0] - reach, half[1] - reach], radius);
    let kind = quad.extra[0];
    if kind == kind::FILL {
        cover(d)
    } else if kind == kind::STROKE {
        let out = amount / 2.0;
        (out.min(d + 0.5) - (-out).max(d - 0.5)).clamp(0.0, 1.0)
    } else {
        soft(d, amount)
    }
}

/// 구운 그림의 한 칸. 칠해진 정도와 거리 값이다.
fn texel(quad: &Instance, sprites: &Sheet<[u8; 2]>, local: [f32; 2]) -> [f32; 2] {
    let [x, y, _, _] = quad.source;
    let found = sprites.get((x + local[0]) as usize, (y + local[1]) as usize);
    found.map(|v| v as f32 / 255.0)
}

fn under(quad: &Instance, sprites: &Sheet<[u8; 2]>, local: [f32; 2]) -> f32 {
    let [spread, shift_x, shift_y, _] = quad.extra;
    let border = |at: [f32; 2]| Sprite::decode(texel(quad, sprites, at)[1], spread);
    let [width, outline_alpha, shadow_alpha, sigma] = quad.under;
    let outline = cover(border(local) - width) * outline_alpha;
    let shadow = match shadow_alpha > 0.0 {
        true => {
            let from = [local[0] - shift_x, local[1] - shift_y];
            let past = |axis: usize, shift: f32| {
                let end = quad.source[axis + 2];
                let at = quad.source[axis] + from[axis];
                if shift < 0.0 { at > end } else { at < end }
            };
            // 그림 밖은 담을 수 있는 가장 먼 거리로 본다.
            let d = if past(0, shift_x) || past(1, shift_y) { spread } else { border(from) };
            soft(d - width, sigma) * shadow_alpha
        }
        false => 0.0,
    };
    1.0 - (1.0 - outline) * (1.0 - shadow)
}

fn picture(quad: &Instance, pictures: &Sheet<[u8; 4]>, local: [f32; 2], turned: bool) -> Option<[f32; 4]> {
    let [x, y, source_w, source_h] = quad.source;
    let [_, _, w, h] = quad.rect;
    if local[0] < 0.0 || local[1] < 0.0 || local[0] >= w || local[1] >= h {
        return None;
    }
    let read = |px: usize, py: usize| pictures.get(px, py).map(|v| v as f32 / 255.0);
    if !turned {
        return Some(read((x + local[0]) as usize, (y + local[1]) as usize));
    }
    let edge = |v: f32, size: f32| (v.min(size - v) + 0.5).clamp(0.0, 1.0);
    let fade = edge(local[0], w) * edge(local[1], h);
    let split = |v: f32, size: f32, start: f32| {
        let v = v.clamp(0.5, size - 0.5) - 0.5;
        let first = v as usize;
        (start as usize + first, start as usize + (first + 1).min(size as usize - 1), v.fract())
    };
    let (x0, x1, kx) = split(local[0] * source_w / w, source_w, x);
    let (y0, y1, ky) = split(local[1] * source_h / h, source_h, y);
    let corners = [read(x0, y0), read(x1, y0), read(x0, y1), read(x1, y1)];
    Some([0, 1, 2, 3].map(|c| {
        let top = corners[0][c] * (1.0 - kx) + corners[1][c] * kx;
        let bottom = corners[2][c] * (1.0 - kx) + corners[3][c] * kx;
        (top * (1.0 - ky) + bottom * ky) * fade
    }))
}
