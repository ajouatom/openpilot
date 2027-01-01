//! carrot `selfdrive/car/parallax_auto.py`, the part that card and controlsd share.

/// The model itself loses 4 km/h in 3 s and 8 km/h in 5 s.
pub fn predicts_braking(times: &[f64], values: &[f64], speed: f64) -> bool {
    if times.len() != values.len()
        || times.len() < 3
        || times[0] != 0.
        || times[times.len() - 1] < 5.
        || !times.iter().chain(values).all(|v| v.is_finite())
        || times.windows(2).any(|pair| pair[0] >= pair[1])
        || (values[0] - speed).abs() >= 5. / 3.6
    {
        return false;
    }
    // The checks above keep 3 s and 5 s inside the forecast.
    let loss = |t: f64| {
        let i = times.partition_point(|&time| time < t);
        let f = (t - times[i - 1]) / (times[i] - times[i - 1]);
        values[0] - (values[i - 1] + f * (values[i] - values[i - 1]))
    };
    loss(3.) >= 4. / 3.6 && loss(5.) >= 8. / 3.6
}
