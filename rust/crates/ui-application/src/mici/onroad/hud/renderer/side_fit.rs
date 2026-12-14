//! Fit the C4 CPU / SR / road debug lines beside the right status column:
//! `_draw_wheel_side_info` of mici/onroad/hud_renderer.py (carrot-wip
//! 00a6815b8, "Separate C4 S3 status from the Jetson badge").

/// The font size and the three lines cut to `available` px; None when there
/// is under 30 px. The font shrinks (to 12 at most) until the first two
/// lines (CPU, SR) fit; a line still too wide loses its tail and ends in
/// "…". `width`: the drawn width of a text at a font size.
pub(super) fn fit(
    width: &dyn Fn(&str, f64) -> f64,
    lines: [&str; 3],
    font: f64,
    available: f64,
) -> Option<(f64, [String; 3])> {
    if available < 30.0 {
        return None;
    }
    let mut font = font;
    while font > 12.0 && width(lines[0], font).max(width(lines[1], font)) > available {
        font -= 1.0;
    }
    let cut = |line: &str| {
        if width(line, font) <= available {
            return line.to_owned();
        }
        let mut line = line.to_owned();
        while !line.is_empty() && width(&format!("{line}…"), font) > available {
            line.pop();
        }
        if line.is_empty() {
            line
        } else {
            line + "…"
        }
    };
    Some((font, lines.map(cut)))
}

#[cfg(test)]
mod tests {
    use super::fit;

    /// Every character is half the font size wide.
    fn width(text: &str, font: f64) -> f64 {
        text.chars().count() as f64 * font * 0.5
    }

    #[test]
    fn lines_shrink_then_lose_their_tail() {
        // under 30 px: nothing is drawn
        assert_eq!(fit(&width, ["CPU: 55", "SR: 15.8", ""], 18.0, 29.0), None);
        // room for everything: unchanged
        let lines = ["CPU: 55", "SR: 15.8", "경부고속도로"];
        let (font, fitted) = fit(&width, lines, 18.0, 100.0).unwrap();
        assert_eq!((font, fitted.each_ref().map(String::as_str)), (18.0, lines));
        // "SR: 15.8" is 72 px at 18: the font shrinks to 16 (64 px)
        let (font, fitted) = fit(&width, ["CPU: 55", "SR: 15.8", ""], 18.0, 64.0).unwrap();
        assert_eq!(
            (font, fitted[1].as_str(), fitted[2].as_str()),
            (16.0, "SR: 15.8", "")
        );
        // the font stops at 12 (48 px); 40 px hold 5 characters and the "…"
        let (font, fitted) = fit(&width, ["CPU: 55", "SR: 15.8", "ab"], 18.0, 40.0).unwrap();
        assert_eq!(font, 12.0);
        assert_eq!(
            fitted.each_ref().map(String::as_str),
            ["CPU: …", "SR: 1…", "ab"]
        );
        // the road name does not shrink the font, it is cut
        let (font, fitted) = fit(&width, ["a", "b", "경부고속도로 서울방향"], 18.0, 63.0).unwrap();
        assert_eq!((font, fitted[2].as_str()), (18.0, "경부고속도로…"));
    }
}
