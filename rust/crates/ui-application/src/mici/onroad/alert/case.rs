//! C4 alert text case, from joongyu01/carrot-wip-dev
//! `mici/onroad/alert_renderer.py` `_mici_case`.

/// The C4 lowercases English alerts by design. Translated text (any
/// non-ASCII, such as Korean) keeps its case so acronyms stay readable:
/// "기어 [R] 상태", "HDA" (not "기어 [r] 상태", "hda").
pub(super) fn mici_case(text: &str) -> String {
    if text.is_ascii() {
        text.to_lowercase()
    } else {
        text.to_owned()
    }
}

#[cfg(test)]
mod tests {
    use super::mici_case;

    #[test]
    fn english_is_lowered_and_translated_text_keeps_its_case() {
        assert_eq!(mici_case("TAKE CONTROL"), "take control");
        assert_eq!(mici_case("Calibrating: 12%"), "calibrating: 12%");
        assert_eq!(mici_case("기어 [R] 상태"), "기어 [R] 상태");
        assert_eq!(mici_case("HDA 사용 가능"), "HDA 사용 가능");
        assert_eq!(mici_case(""), "");
    }
}
