//! Python int(str)/int(bytes) normalization for typed Params and environment values.
pub use openpilot_ui_core::typed_text::{integer_bytes, integer_text};

pub fn integer_value(
    params: &dyn super::Read,
    key: &str,
    return_default: bool,
) -> Result<Option<String>, crate::Error> {
    let value = params.bytes(key)?.as_deref().and_then(integer_bytes);
    Ok(value.or_else(|| {
        return_default
            .then(|| {
                openpilot_params::metadata(key)
                    .and_then(|item| item.default)
                    .and_then(integer_text)
            })
            .flatten()
    }))
}
pub fn integer(
    params: &dyn super::Read,
    key: &str,
    return_default: bool,
) -> Result<Option<i32>, crate::Error> {
    integer_value(params, key, return_default)?
        .map(|value| {
            value
                .parse()
                .map_err(|_| crate::Error::Parameter(key.into()))
        })
        .transpose()
}
