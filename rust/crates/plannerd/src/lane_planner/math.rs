use crate::Error;

// Preserve scalar broadcasting for single-valued lane inputs.
pub(super) fn samples(values: &[f64]) -> Option<[f64; 33]> {
    match values {
        [single] => Some([*single; 33]),
        _ => values.try_into().ok(),
    }
}

pub(super) fn value(values: &[f64], index: usize) -> Result<f64, Error> {
    let index = if values.len() == 1 { 0 } else { index };
    values
        .get(index)
        .copied()
        .ok_or(Error::Contract("lane vector index"))
}
