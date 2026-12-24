use scene::Rgba;

/// 흐린 가장자리. `d`는 도형 경계까지의 거리(밖이 양수)이고 셰이더의 `soft`와 같은 식이다.
pub(crate) fn soft(d: f32, sigma: f32) -> f32 {
    let x = d / (sigma.max(0.01) * core::f32::consts::SQRT_2);
    0.5 * (1.0 - erf(x))
}

/// `soft`가 `level`보다 옅어지는 거리. 흐림(표준편차)의 몇 배인지로 준다.
pub(crate) fn soft_reach(level: f32) -> f32 {
    let (mut near, mut far) = (0.0, 5.0);
    for _ in 0..7 {
        let middle = (near + far) / 2.0;
        if soft(middle, 1.0) > level { near = middle } else { far = middle }
    }
    far
}

/// Abramowitz · Stegun 7.1.27
fn erf(x: f32) -> f32 {
    let a = x.abs();
    let t = 1.0 + a * (0.278393 + a * (0.230389 + a * (0.000972 + a * 0.078108)));
    let t = t * t;
    x.signum() * (1.0 - 1.0 / (t * t))
}

/// 둥근 네모 경계까지의 거리. `p`는 가운데에서 잰 자리다.
pub(crate) fn rounded_distance(p: [f32; 2], half: [f32; 2], radius: f32) -> f32 {
    let qx = p[0].abs() - half[0] + radius;
    let qy = p[1].abs() - half[1] + radius;
    qx.max(0.0).hypot(qy.max(0.0)) + qx.max(qy).min(0.0) - radius
}

pub(crate) fn cover(d: f32) -> f32 {
    (0.5 - d).clamp(0.0, 1.0)
}

/// 글자 가장자리를 얼마나 굵힐지. 브라우저는 밝은 글자의 가장자리를 밝혀 굵어 보이게 하고 디자인도 그 화면으로 정했다.
/// 검은 글자는 그대로 두고 그 사이는 밝기를 따른다. 디자인 원본과 견주어 맞춘 값이다.
pub(crate) fn boldness(color: Rgba) -> f32 {
    2.4 * (0.299 * color.r + 0.587 * color.g + 0.114 * color.b)
}

/// 칠해진 정도 `c`를 굵힌다. 0 과 1 은 그대로다. `cover.frag`와 같은 식이다.
pub(crate) fn bolder(c: f32, boldness: f32) -> f32 {
    c * (boldness + 1.0) / (c * boldness + 1.0)
}

/// 빛의 끝에서 빼는 값. `exp(-4.5)`
const GLOW_EDGE: f32 = 0.011_108_997;

/// 가운데 1 에서 가장자리 0 으로 떨어지는 빛
pub(crate) fn glow(u2: f32) -> f32 {
    (((-4.5 * u2).exp() - GLOW_EDGE) / (1.0 - GLOW_EDGE)).max(0.0)
}

/// 빛이 `level`보다 옅어지는 거리. 반지름의 몇 배인지로 준다.
pub(crate) fn glow_reach(level: f32) -> f32 {
    ((GLOW_EDGE + (1.0 - GLOW_EDGE) * level.clamp(0.0, 1.0)).ln() / -4.5).max(0.0).sqrt()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn soft_edge_is_half_on_the_border() {
        assert!((soft(0.0, 3.0) - 0.5).abs() < 1e-4);
        assert!(soft(-9.0, 3.0) > 0.995 && soft(9.0, 3.0) < 0.005);
    }

    #[test]
    fn distance_is_negative_inside() {
        assert_eq!(rounded_distance([0.0, 0.0], [10.0, 5.0], 2.0), -5.0);
        assert!((rounded_distance([13.0, 9.0], [10.0, 5.0], 0.0) - 5.0).abs() < 1e-5);
    }

    #[test]
    fn glow_fades_out_completely() {
        assert!((glow(0.0) - 1.0).abs() < 1e-5 && glow(1.0).abs() < 1e-5);
    }

    #[test]
    fn nothing_is_seen_past_the_reach() {
        for level in [0.002, 0.005, 0.1] {
            let (soft_end, glow_end) = (soft_reach(level), glow_reach(level));
            assert!(soft(soft_end, 1.0) <= level && soft(soft_end - 0.05, 1.0) > level);
            assert!((glow(glow_end * glow_end) - level).abs() < 1e-4);
        }
    }
}
