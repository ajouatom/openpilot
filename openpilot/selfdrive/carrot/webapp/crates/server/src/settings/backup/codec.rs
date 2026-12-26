//! Wire formats shared with server/services/params.py. Eligibility and value
//! validation belong to the caller, including reporting unresolved short codes.
mod binary;
mod json;
#[cfg(test)]
mod tests;

use base64::{
    Engine,
    engine::general_purpose::{URL_SAFE, URL_SAFE_NO_PAD},
};
use brotli_decompressor::{BrotliDecompressStream, BrotliResult, BrotliState, StandardAlloc};
use flate2::{Compression, Decompress, FlushDecompress, Status, write::ZlibEncoder};
use serde_json::Value;
use sha2::{Digest, Sha256};
use std::{collections::BTreeMap, io::Write};

type Values = BTreeMap<String, Value>;
pub(super) const MAX_BYTES: usize = 1024 * 1024;
const MAX_QR: usize = 8192;
const QR_V40_L_ALPHANUMERIC: usize = 4296;
const MAX_VALUES: usize = 4096;
const ALPHABET: &[u8] = b"0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ $%*+-./:";

pub(super) fn encode(values: &BTreeMap<String, String>, names: &[&str]) -> Result<String, ()> {
    let raw = binary::encode(values, names)?;
    let mut encoder = ZlibEncoder::new(Vec::new(), Compression::best());
    encoder.write_all(&raw).map_err(|_| ())?;
    let compressed = encoder.finish().map_err(|_| ())?;
    let size = 6 + (compressed.len() * 3).div_ceil(2) + 12;
    if size > QR_V40_L_ALPHANUMERIC {
        return Err(());
    }
    let digest = format!("{:X}", Sha256::digest(&compressed));
    Ok(format!("CQR4:{}:{}", base45(&compressed), &digest[..12]))
}

pub(super) fn decode(input: &str, names: &[&str]) -> Result<Values, ()> {
    if input.len() > MAX_BYTES {
        return Err(());
    }
    let text = input.trim();
    if text.starts_with('{') {
        return json::file(text.as_bytes(), false);
    }
    if input.len() > MAX_QR {
        return Err(());
    }
    let (version, body) = match text.split_at_checked(5).ok_or(())? {
        ("CQR1.", body) => (1, body),
        ("CQR2.", body) => (2, body),
        ("CQR3:", body) => (3, body),
        ("CQR4:", body) => (4, body),
        _ => return Err(()),
    };
    // Colon is also a digit in Base45.
    let (encoded, checksum) = body
        .rsplit_once(if version <= 2 { '.' } else { ':' })
        .ok_or(())?;
    let compressed = if version <= 2 {
        let engine = if encoded.ends_with('=') {
            URL_SAFE
        } else {
            URL_SAFE_NO_PAD
        };
        engine.decode(encoded).map_err(|_| ())?
    } else {
        unbase45(encoded)?
    };
    let digest = format!("{:X}", Sha256::digest(&compressed));
    if !digest[..if version == 1 { 16 } else { 12 }].eq_ignore_ascii_case(checksum) {
        return Err(());
    }
    let raw = inflate(&compressed, version == 3)?;
    match version {
        1 => json::file(&raw, true),
        2 => json::v2(&raw, names),
        _ => binary::decode(&raw, version, names),
    }
}

// Require the end marker and consumption of *all* input. A reader that returns
// EOF at the output limit would also accept truncated or concatenated streams.
fn inflate(input: &[u8], brotli: bool) -> Result<Vec<u8>, ()> {
    let mut raw = vec![0; MAX_BYTES + 1];
    let size = if brotli {
        let mut state = BrotliState::new_strict(
            StandardAlloc::default(),
            StandardAlloc::default(),
            StandardAlloc::default(),
        );
        let (mut remaining, mut space) = (input.len(), raw.len());
        let mut written = 0;
        let status = BrotliDecompressStream(
            &mut remaining,
            &mut 0,
            input,
            &mut space,
            &mut written,
            &mut raw,
            &mut 0,
            &mut state,
        );
        if !matches!(status, BrotliResult::ResultSuccess) || remaining != 0 {
            return Err(());
        }
        written
    } else {
        let mut decoder = Decompress::new(true);
        let status = decoder
            .decompress(input, &mut raw, FlushDecompress::Finish)
            .map_err(|_| ())?;
        if status != Status::StreamEnd || decoder.total_in() != input.len() as u64 {
            return Err(());
        }
        decoder.total_out() as usize
    };
    if size > MAX_BYTES {
        return Err(());
    }
    raw.truncate(size);
    Ok(raw)
}

fn base45(bytes: &[u8]) -> String {
    let mut text = String::new();
    for chunk in bytes.chunks(2) {
        let n = match chunk {
            [hi, lo] => u16::from_be_bytes([*hi, *lo]) as usize,
            _ => chunk[0] as usize,
        };
        text.push(ALPHABET[n % 45] as char);
        text.push(ALPHABET[n / 45 % 45] as char);
        if chunk.len() == 2 {
            text.push(ALPHABET[n / 2025] as char);
        }
    }
    text
}

fn unbase45(text: &str) -> Result<Vec<u8>, ()> {
    let mut bytes = Vec::new();
    for chunk in text.as_bytes().chunks(3) {
        let mut n = 0;
        for c in chunk.iter().rev() {
            n = n * 45 + ALPHABET.iter().position(|digit| digit == c).ok_or(())?;
        }
        match chunk.len() {
            3 => bytes.extend(u16::try_from(n).map_err(|_| ())?.to_be_bytes()),
            2 => bytes.push(u8::try_from(n).map_err(|_| ())?),
            _ => return Err(()),
        }
    }
    Ok(bytes)
}

fn codes<'a>(names: &[&'a str], width: usize) -> BTreeMap<Vec<u8>, Option<&'a str>> {
    let mut result = BTreeMap::new();
    for &name in names {
        let key = Sha256::digest(name)[..width].to_vec();
        result
            .entry(key)
            .and_modify(|previous| {
                if *previous != Some(name) {
                    *previous = None;
                }
            })
            .or_insert(Some(name));
    }
    result
}

fn insert(values: &mut Values, name: String, value: Value) -> Result<(), ()> {
    if values.len() >= MAX_VALUES || values.insert(name, value).is_some() {
        return Err(());
    }
    Ok(())
}
