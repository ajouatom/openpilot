/// 흐린 가장자리. `d`는 도형 경계까지의 거리(밖이 양수)이고 셰이더의 `soft`와 같은 식이다.
pub(crate) fn soft(d: f32, sigma: f32) -> f32 {
    let x = d / (sigma.max(0.01) * core::f32::consts::SQRT_2);
    0.5 * (1.0 - erf(x))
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

/// 가운데 1 에서 가장자리 0 으로 떨어지는 빛
pub(crate) fn glow(u2: f32) -> f32 {
    const EDGE: f32 = 0.011_108_997;
    (((-4.5 * u2).exp() - EDGE) / (1.0 - EDGE)).max(0.0)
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
}
