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
    pub x: f32,
    pub scale: f32,
    pub bars_x: f32,
}

/// At x=114 the full grid ends at x=301.
pub(super) fn row(left: f32, right: f32, route: bool, cpus: u32) -> Option<Row> {
    let width = if route { 187. } else { 124. };
    let space = right - left;
    if space < width * 0.65 {
        return None;
    }
    // Preserve the readings before sacrificing a field to an undersized graph.
    let room = space - usage_bars::min_width(cpus);
    let available = if room >= width * 0.65 { room } else { space };
    let used = available.min(width);
    Some(Row {
        x: left,
        scale: used / width,
        bars_x: left + used,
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
        for offset in [-536., 0., 73., 536.] {
            for right in [406., 410., 415., 419., 435., 439.] {
                for (route, bars) in [(true, 301.), (false, 238.)] {
                    let r = row(offset + 114., offset + right, route, 8).unwrap();
                    assert_eq!((r.x, r.bars_x), (offset + 114., offset + bars));
                    assert!(r.bars_x + usage_bars::min_width(8) <= offset + right);
                }
            }
        }
        assert!(row(114., 200., true, 8).is_none());
    }
}
