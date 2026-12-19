//! Fixed C4 header fields. The numeric readouts stay still when a link badge disappears.
use super::usage_bars;

/// carrot-man appends its route speed to szPosRoadName, including when the
/// road name is empty. Keep road text and any other diagnostic intact.
pub(super) fn road_and_route(text: &str) -> (&str, Option<String>) {
    let text = text.trim();
    let (road, suffix) = text.rsplit_once(char::is_whitespace).unwrap_or(("", text));
    let speed = suffix
        .strip_prefix("route=")
        .and_then(|value| value.parse::<f64>().ok())
        .filter(|speed| speed.is_finite());
    match speed {
        Some(value) => (road.trim_end(), Some(format!("{value:.0}"))),
        None => (text, None),
    }
}

pub(super) struct Row {
    pub x: f64,
    pub scale: f64,
    pub bars_x: f64,
}

/// Normal: 125..307, followed by 8 CPU and one GPU bar. With the clock,
/// the readouts move to 177..334. Reserve space for actual reported cores.
pub(super) fn row(left: f64, right: f64, clock: bool, route: bool, cpus: u32) -> Option<Row> {
    let x = left + if clock { 52.0 } else { 0.0 };
    let width = if route { 182.0 } else { 128.0 };
    let preferred: f64 = if clock { 157.0 / 182.0 } else { 1.0 };
    let space = right - x;
    if space < width * 0.65 {
        return None;
    }
    // In a very tight layout, keep the readings and omit bars that do not fit.
    let room = space - usage_bars::min_width(cpus);
    let available = if room >= width * 0.65 { room } else { space };
    let scale = preferred.min(available / width);
    Some(Row {
        x,
        scale,
        bars_x: x + width * scale,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_a_numeric_route_suffix_becomes_a_readout() {
        for (input, name, value) in [
            ("route=300.0", "", "300"),
            ("경부고속도로 route=93.7", "경부고속도로", "94"),
            (
                "  서울로 60,turn,right route=70.0 ",
                "서울로 60,turn,right",
                "70",
            ),
        ] {
            let (road, speed) = road_and_route(input);
            assert_eq!((road, speed.as_deref()), (name, Some(value)));
        }
        for raw in [
            "",
            "경부고속도로",
            "route=NaN",
            "route=",
            "route=9 East",
            "myroute=29",
        ] {
            assert_eq!(road_and_route(raw), (raw, None));
        }
    }

    #[test]
    fn link_icons_only_change_the_bars() {
        for right in [381., 390., 408., 417.] {
            let plain = row(125., right, false, true, 8).unwrap();
            assert_eq!((plain.x, plain.bars_x), (125., 307.));
            let clock = row(125., right, true, true, 8).unwrap();
            assert_eq!((clock.x, clock.bars_x), (177., 334.));
        }
        // A translated HUD and a missing route still use the same grid.
        let road_only = row(145., 401., false, false, 8).unwrap();
        assert_eq!((road_only.x, road_only.bars_x), (145., 273.));
        assert!(row(125., 200., true, true, 8).is_none());
    }
}
