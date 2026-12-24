use super::{MAX_BYTES, MAX_VALUES, Values, codes, insert};
use sha2::{Digest, Sha256};
use std::{
    collections::{BTreeMap, BTreeSet},
    fmt::Write,
};

const WIDTH: usize = 2;

pub(super) fn encode(values: &BTreeMap<String, String>, names: &[&str]) -> Result<Vec<u8>, ()> {
    if values.len() > MAX_VALUES {
        return Err(());
    }
    let unique: BTreeMap<_, _> = codes(names, WIDTH)
        .into_iter()
        .filter_map(|(code, name)| Some((name?, code)))
        .collect();
    let names: BTreeSet<_> = names.iter().copied().collect();
    let mut schema = Sha256::new();
    schema.update([WIDTH as u8]);
    schema.update(names.into_iter().collect::<Vec<_>>().join("\n"));
    let mut raw = vec![4, WIDTH as u8];
    raw.extend(&schema.finalize()[..4]);
    let count = values
        .keys()
        .filter(|k| unique.contains_key(k.as_str()))
        .count();
    put_int(&mut raw, count as u64);
    for (name, value) in values {
        if let Some(code) = unique.get(name.as_str()) {
            raw.extend(code);
            put_value(&mut raw, value)?;
        }
    }
    // Collisions and names absent from the short-code catalog travel verbatim.
    put_int(&mut raw, (values.len() - count) as u64);
    for (name, value) in values {
        if !unique.contains_key(name.as_str()) {
            put_text(&mut raw, name)?;
            put_value(&mut raw, value)?;
        }
    }
    (raw.len() <= MAX_BYTES).then_some(raw).ok_or(())
}

fn put_int(raw: &mut Vec<u8>, mut n: u64) {
    while n >= 128 {
        raw.push(n as u8 | 128);
        n >>= 7;
    }
    raw.push(n as u8);
}

fn put_text(raw: &mut Vec<u8>, text: &str) -> Result<(), ()> {
    put_int(raw, text.len() as u64);
    if text.len() > MAX_BYTES.saturating_sub(raw.len()) {
        return Err(());
    }
    raw.extend(text.as_bytes());
    Ok(())
}

fn put_value(raw: &mut Vec<u8>, text: &str) -> Result<(), ()> {
    match text {
        "" => raw.push(0),
        "0" => raw.push(1),
        "1" => raw.push(2),
        _ => match text.parse::<i64>() {
            Ok(n) if text == n.to_string() => {
                raw.push(3);
                put_int(raw, ((n << 1) ^ (n >> 63)) as u64);
            }
            _ => {
                raw.push(4);
                put_text(raw, text)?;
            }
        },
    }
    Ok(())
}

pub(super) fn decode(raw: &[u8], version: u8, names: &[&str]) -> Result<Values, ()> {
    let mut data = Reader(raw);
    if data.byte()? != version {
        return Err(());
    }
    let width = usize::from(data.byte()?);
    if !(1..=8).contains(&width) {
        return Err(());
    }
    // As in the Python reader, schema changes between releases are expected.
    data.take(4)?;
    let catalog = codes(names, width);
    let mut values = Values::new();
    let pairs = data.size()?;
    if pairs > MAX_VALUES {
        return Err(());
    }
    for _ in 0..pairs {
        let code = data.take(width)?;
        let name = match catalog.get(code) {
            Some(Some(name)) => (*name).to_owned(),
            _ => {
                let mut label = String::from("#");
                for byte in code {
                    write!(label, "{byte:02X}").map_err(|_| ())?;
                }
                label
            }
        };
        insert(&mut values, name, data.value()?.into())?;
    }
    let named = data.size()?;
    if named > MAX_VALUES - pairs {
        return Err(());
    }
    for _ in 0..named {
        insert(&mut values, data.text()?, data.value()?.into())?;
    }
    data.0.is_empty().then_some(values).ok_or(())
}

struct Reader<'a>(&'a [u8]);

impl<'a> Reader<'a> {
    fn take(&mut self, len: usize) -> Result<&'a [u8], ()> {
        let (bytes, rest) = self.0.split_at_checked(len).ok_or(())?;
        self.0 = rest;
        Ok(bytes)
    }

    fn byte(&mut self) -> Result<u8, ()> {
        Ok(self.take(1)?[0])
    }

    fn int(&mut self) -> Result<u64, ()> {
        let mut n = 0;
        for shift in (0..64).step_by(7) {
            let b = self.byte()?;
            if (shift == 63 && b > 1) || (shift != 0 && b == 0) {
                return Err(());
            }
            n |= u64::from(b & 127) << shift;
            if b < 128 {
                return Ok(n);
            }
        }
        Err(())
    }

    fn size(&mut self) -> Result<usize, ()> {
        usize::try_from(self.int()?).map_err(|_| ())
    }

    fn text(&mut self) -> Result<String, ()> {
        let size = self.size()?;
        Ok(std::str::from_utf8(self.take(size)?)
            .map_err(|_| ())?
            .to_owned())
    }

    fn value(&mut self) -> Result<String, ()> {
        match self.byte()? {
            0 => Ok(String::new()),
            1 => Ok("0".into()),
            2 => Ok("1".into()),
            3 => {
                let n = self.int()?;
                Ok(((n >> 1) as i64 ^ -((n & 1) as i64)).to_string())
            }
            4 => self.text(),
            _ => Err(()),
        }
    }
}
