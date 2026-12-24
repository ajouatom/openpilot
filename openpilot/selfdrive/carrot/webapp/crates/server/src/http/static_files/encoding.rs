//! Accept-Encoding weights (RFC 9110 §12.5.3). Identity is the fallback,
//! unless the client explicitly ranks it or rules it out.
use super::{HeaderMap, Representation, header};

#[derive(Default)]
struct Preferences {
    br: Option<u16>,
    gzip: Option<u16>,
    identity: Option<u16>,
    wildcard: Option<u16>,
}

fn weight(parameter: &str) -> Option<u16> {
    let (key, value) = parameter.trim().split_once('=')?;
    if !key.trim().eq_ignore_ascii_case("q") {
        return None;
    }
    let value = value.trim();
    let (whole, fraction) = value.split_once('.').unwrap_or((value, ""));
    if fraction.len() > 3 || !fraction.bytes().all(|b| b.is_ascii_digit()) {
        return None;
    }
    match whole {
        "1" if fraction.bytes().all(|b| b == b'0') => Some(1000),
        "0" => Some(
            fraction
                .bytes()
                .zip([100, 10, 1])
                .map(|(b, place)| u16::from(b - b'0') * place)
                .sum(),
        ),
        _ => None,
    }
}

impl Preferences {
    fn parse(headers: &HeaderMap) -> Self {
        let mut prefs = Self::default();
        for item in headers
            .get_all(header::ACCEPT_ENCODING)
            .iter()
            .filter_map(|line| line.to_str().ok())
            .flat_map(|line| line.split(','))
        {
            let (name, q) = match item.split_once(';') {
                Some((name, parameter)) => (name.trim(), weight(parameter).unwrap_or(0)),
                None => (item.trim(), 1000),
            };
            let slot = if name.eq_ignore_ascii_case("br") {
                &mut prefs.br
            } else if name.eq_ignore_ascii_case("gzip") || name.eq_ignore_ascii_case("x-gzip") {
                &mut prefs.gzip
            } else if name.eq_ignore_ascii_case("identity") {
                &mut prefs.identity
            } else if name == "*" {
                &mut prefs.wildcard
            } else {
                continue;
            };
            *slot = Some(q.max(slot.unwrap_or(0)));
        }
        prefs
    }
}

/// Whether an answer made for this request may be sent as gzip.
pub(in crate::http) fn gzip(headers: &HeaderMap) -> bool {
    let prefs = Preferences::parse(headers);
    prefs.gzip.or(prefs.wildcard).unwrap_or(0) > 0
}

pub(super) fn select<'a>(
    headers: &HeaderMap,
    available: &'a [Representation],
) -> Option<&'a Representation> {
    let prefs = Preferences::parse(headers);
    // In a tie prefer a compressed representation, then Brotli.
    let mut best = None;
    let mut score = 0;
    for variant in available {
        let q = match variant.coding {
            Some("br") => prefs.br.or(prefs.wildcard).unwrap_or(0),
            Some("gzip") => prefs.gzip.or(prefs.wildcard).unwrap_or(0),
            None => prefs
                .identity
                .unwrap_or(u16::from(prefs.wildcard != Some(0))),
            _ => continue,
        };
        if q > 0 && q >= score {
            best = Some(variant);
            score = q;
        }
    }
    best
}
