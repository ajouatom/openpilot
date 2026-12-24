//! JSON 값을 디자인 시스템의 `normalize.mjs` 와 같은 규칙으로 읽는다.
//! 없는 이름은 `Value::Null` 로 다룬다. `null` 과 구별해야 하는 곳만 `Value::get` 을 쓴다.

use serde_json::Value;

/// 숫자로 읽히면 숫자. 참거짓은 1과 0이고, 빈 문자열은 값이 없는 것이다.
pub fn number(value: &Value) -> Option<f64> {
    let number = match value {
        Value::Number(number) => number.as_f64()?,
        Value::Bool(on) => f64::from(u8::from(*on)),
        Value::String(text) if text.is_empty() => return None,
        Value::String(text) => match text.trim() {
            "" => 0.0,
            digits => digits.parse().ok()?,
        },
        _ => return None,
    };
    number.is_finite().then_some(number)
}

pub fn single(value: &Value) -> Option<f32> {
    number(value).map(|number| number as f32)
}

pub fn single_or(value: &Value, fallback: f32) -> f32 {
    single(value).unwrap_or(fallback)
}

/// 반은 큰 쪽으로 올린다. `f64::round` 는 음수의 반을 0에서 먼 쪽으로 보내 JS 와 다르다.
pub fn round(number: f64) -> i32 {
    (number + 0.5).floor() as i32
}

pub fn integer(value: &Value) -> Option<i32> {
    number(value).map(round)
}

pub fn integer_or(value: &Value, fallback: i32) -> i32 {
    integer(value).unwrap_or(fallback)
}

pub fn flag(value: &Value) -> bool {
    match value {
        Value::Bool(on) => *on,
        Value::Number(number) => number.as_f64() == Some(1.0),
        Value::String(text) => text == "true" || text == "1",
        _ => false,
    }
}

/// 이름이 아예 없을 때만 `fallback`. `null` 은 거짓이다.
pub fn flag_or(object: &Value, key: &str, fallback: bool) -> bool {
    object.get(key).map_or(fallback, flag)
}

/// 0과 거짓은 빈 문자열이다.
pub fn text(value: &Value) -> String {
    match value {
        Value::String(text) => text.clone(),
        Value::Number(number) if number.as_f64() != Some(0.0) => number.to_string(),
        Value::Bool(true) => "true".to_owned(),
        _ => String::new(),
    }
}

/// 앞에서부터 처음으로 비어 있지 않은 글자. 모두 비었으면 빈 문자열.
pub fn first_text<const N: usize>(values: [&Value; N]) -> String {
    values.into_iter().map(text).find(|text| !text.is_empty()).unwrap_or_default()
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn numbers_follow_js() {
        assert_eq!(number(&json!("3.5")), Some(3.5));
        assert_eq!(number(&json!(" 2 ")), Some(2.0));
        assert_eq!(number(&json!(true)), Some(1.0));
        for nothing in [json!(null), json!(""), json!("abc"), json!("inf"), json!([1]), json!({})] {
            assert_eq!(number(&nothing), None, "{nothing}");
        }
        assert_eq!([round(2.5), round(-2.5), round(-0.4)], [3, -2, 0]);
    }

    #[test]
    fn flags_follow_js() {
        for on in [json!(true), json!(1), json!(1.0), json!("true"), json!("1")] {
            assert!(flag(&on), "{on}");
        }
        for off in [json!(false), json!(2), json!("yes"), json!(null), json!({})] {
            assert!(!flag(&off), "{off}");
        }
        let object = json!({ "empty": null });
        assert!(flag_or(&object, "missing", true));
        assert!(!flag_or(&object, "empty", true));
    }

    #[test]
    fn text_skips_empty_values() {
        assert_eq!(text(&json!(0)), "");
        assert_eq!(text(&json!(7)), "7");
        assert_eq!(first_text([&json!(null), &json!(""), &json!("b"), &json!("c")]), "b");
    }
}
