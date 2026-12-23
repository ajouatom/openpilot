/// a 에서 b 까지 k 만큼 간 값.
pub fn lerp(a: f32, b: f32, k: f32) -> f32 {
    a + (b - a) * k
}

/// `from`에서 0, `to`에서 1 이 되는 비율.
pub fn share(value: f32, from: f32, to: f32) -> f32 {
    ((value - from) / (to - from)).clamp(0.0, 1.0)
}

/// JS 의 Math.round 와 같다. 딱 절반이면 위로 올린다.
pub fn round(value: f32) -> i32 {
    (value + 0.5).floor() as i32
}

/// 999m 까지는 미터, 그 뒤는 소수 한 자리 킬로미터.
pub fn distance_text(meters: f32) -> String {
    match meters {
        m if m < 0.0 || m.is_nan() => String::new(),
        m if m < 1000.0 => format!("{}m", round(m)),
        m => format!("{:.1}km", m / 1000.0),
    }
}
