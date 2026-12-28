use super::{MAX_VALUES, Values, codes, insert};
use base64::{Engine, engine::general_purpose::URL_SAFE_NO_PAD};
use serde::{
    Deserialize, Deserializer,
    de::{Error, MapAccess, SeqAccess, Visitor},
};
use serde_json::{Value, value::RawValue};
use std::{collections::BTreeMap, fmt};

// Keep the envelope borrowed until we know which fields contain settings.
// Deserializing into Value immediately would silently overwrite repeated keys.
struct Fields;

impl<'de> Visitor<'de> for Fields {
    type Value = BTreeMap<String, &'de RawValue>;

    fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("backup fields")
    }

    fn visit_map<A: MapAccess<'de>>(self, mut map: A) -> Result<Self::Value, A::Error> {
        let mut result = BTreeMap::new();
        while let Some((name, raw)) = map.next_entry()? {
            if result.len() >= MAX_VALUES || result.insert(name, raw).is_some() {
                return Err(A::Error::custom("invalid backup fields"));
            }
        }
        Ok(result)
    }

    fn visit_seq<A: SeqAccess<'de>>(self, mut seq: A) -> Result<Self::Value, A::Error> {
        let mut result = BTreeMap::new();
        while let Some((code, raw)) = seq.next_element()? {
            if result.len() >= MAX_VALUES || result.insert(code, raw).is_some() {
                return Err(A::Error::custom("invalid backup pairs"));
            }
        }
        Ok(result)
    }
}

fn object(raw: &[u8]) -> Result<BTreeMap<String, &RawValue>, ()> {
    let mut reader = serde_json::Deserializer::from_slice(raw);
    let result = reader.deserialize_map(Fields).map_err(|_| ())?;
    reader.end().map_err(|_| ())?;
    Ok(result)
}

fn value(raw: &RawValue) -> Result<Value, ()> {
    serde_json::from_str(raw.get()).map_err(|_| ())
}

pub(super) fn file(raw: &[u8], v1: bool) -> Result<Values, ()> {
    let mut fields = object(raw)?;
    if v1
        && (value(fields.get("type").ok_or(())?)? != "params_backup"
            || value(fields.get("version").ok_or(())?)? != 1)
    {
        return Err(());
    }
    if let Some(wrapped) = fields.remove("values") {
        let nested = object(wrapped.get().as_bytes())?;
        if fields.keys().any(|name| nested.contains_key(name)) {
            return Err(());
        }
        fields = nested;
    } else if v1 {
        return Err(());
    }
    fields
        .into_iter()
        .map(|(key, raw)| Ok((key, value(raw)?)))
        .collect()
}

// serde's struct representation handles both [2, pairs, named?] and {v,d,n?}.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct V2<'a> {
    v: u8,
    #[serde(borrow)]
    d: &'a RawValue,
    #[serde(default, borrow)]
    n: Option<&'a RawValue>,
}

pub(super) fn v2(raw: &[u8], names: &[&str]) -> Result<Values, ()> {
    let envelope: V2 = serde_json::from_slice(raw).map_err(|_| ())?;
    if envelope.v != 2 {
        return Err(());
    }
    let mut reader = serde_json::Deserializer::from_str(envelope.d.get());
    let pairs = reader.deserialize_seq(Fields).map_err(|_| ())?;
    let catalog = codes(names, 3);
    let mut values = Values::new();
    for (code, raw) in pairs {
        if code.len() != 4 {
            return Err(());
        }
        let bytes = URL_SAFE_NO_PAD.decode(&code).map_err(|_| ())?;
        let name = match catalog.get(&bytes) {
            Some(Some(name)) => (*name).to_owned(),
            _ => format!("#{code}"),
        };
        insert(&mut values, name, value(raw)?)?;
    }
    if let Some(named) = envelope.n {
        for (name, raw) in object(named.get().as_bytes())? {
            insert(&mut values, name, value(raw)?)?;
        }
    }
    Ok(values)
}
