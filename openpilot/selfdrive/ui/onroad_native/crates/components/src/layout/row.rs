use arrayvec::ArrayString;

/// 매 화면 새로 잇는 한 줄. 자리를 새로 잡지 않는다. 화면 폭보다 넉넉해 넘치는 글자는 어차피 `…`가 된다.
pub type Row = ArrayString<192>;

/// `parts`를 빈틈없이 잇는다.
pub fn row<'t>(parts: impl IntoIterator<Item = &'t str>) -> Row {
    let mut out = Row::new();
    for letter in parts.into_iter().flat_map(str::chars) {
        if out.try_push(letter).is_err() {
            break;
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_very_long_row_is_cut_between_letters() {
        assert_eq!(row(["우", " ›"]).as_str(), "우 ›");
        assert_eq!(row(["가나다"; 40]).chars().count(), 64);
    }
}
