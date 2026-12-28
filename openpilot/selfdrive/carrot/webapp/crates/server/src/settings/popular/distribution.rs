//! Keep fleet data scoped to the requested vehicle and the local catalog.
use super::context::Context;
use crate::settings::valid_setting;
use carrot_protocol::{
    popular::{PopularBucket, PopularDistribution},
    settings::{SettingSpec, SettingValue},
};
use serde::Deserialize;
use serde_json::value::RawValue;
use std::collections::BTreeMap;

#[derive(Deserialize)]
struct Response<'a> {
    ok: bool,
    car_key_type: String,
    car_key: String,
    settings_hash: String,
    #[serde(borrow)]
    popular_values: BTreeMap<String, &'a RawValue>,
}

#[derive(Deserialize)]
struct Entry {
    sample: u32,
    value: SettingValue,
    count: Option<u32>,
    share: Option<f64>,
    top_values: Vec<Bucket>,
}

#[derive(Deserialize)]
struct Bucket {
    value: SettingValue,
    count: u32,
    share: Option<f64>,
}

pub(super) fn decode(bytes: &[u8], ctx: &Context) -> Option<BTreeMap<String, PopularDistribution>> {
    let response: Response = serde_json::from_slice(bytes).ok()?;
    if !response.ok
        || response.car_key_type != "CarSelected3"
        || response.car_key != ctx.car
        || response.settings_hash != ctx.hash
    {
        return None;
    }
    let mut values = BTreeMap::new();
    for (name, raw) in response.popular_values {
        if let Some(spec) = ctx.specs.get(&name)
            && let Some(data) = distribution(raw, spec)
        {
            values.insert(name, data);
        }
    }
    Some(values)
}

fn distribution(raw: &RawValue, spec: &SettingSpec) -> Option<PopularDistribution> {
    let entry: Entry = serde_json::from_str(raw.get()).ok()?;
    let sample = entry.sample;
    if sample == 0 || entry.top_values.len() > 10 || !valid_setting(spec, &entry.value) {
        return None;
    }
    // CPV only returns the top ten. Their counts need not exhaust the sample.
    let matches_share = |share: Option<f64>, count: u32| {
        share.is_none_or(|s| (s - f64::from(count) / f64::from(sample)).abs() <= f64::EPSILON)
    };
    let mut remaining = sample;
    let mut top_values: Vec<PopularBucket> = Vec::new();
    for Bucket {
        value,
        count,
        share,
    } in entry.top_values
    {
        remaining = remaining.checked_sub(count)?;
        if count == 0 || !matches_share(share, count) || top_values.iter().any(|b| b.value == value)
        {
            return None;
        }
        if valid_setting(spec, &value) {
            top_values.push(PopularBucket { value, count });
        }
    }
    top_values.sort_by(|a, b| {
        b.count
            .cmp(&a.count)
            .then_with(|| match (&a.value, &b.value) {
                (SettingValue::Number(x), SettingValue::Number(y)) => x.cmp(y),
                (SettingValue::Text(x), SettingValue::Text(y)) => x.cmp(y),
                _ => unreachable!("catalog enforces a single type"),
            })
    });
    let first = top_values.first()?;
    if first.value != entry.value
        || entry.count.is_some_and(|n| n != first.count)
        || !matches_share(entry.share, first.count)
    {
        return None;
    }
    Some(PopularDistribution { sample, top_values })
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn scoped_response_keeps_full_sample_and_isolates_invalid_entries() {
        let ctx = Context {
            car: "TEST".into(),
            hash: "catalog".into(),
            specs: crate::settings::snapshot(String::new(), false, 4)
                .unwrap()
                .items
                .into_iter()
                .map(|(key, item)| (key, item.spec))
                .collect(),
            upload: None,
        };
        let mut body = json!({
            "ok": true, "car_key_type": "CarSelected3", "car_key": "TEST",
            "settings_hash": "catalog", "popular_values": {}
        });
        let read = |body: &serde_json::Value| decode(&serde_json::to_vec(body).unwrap(), &ctx);
        assert!(read(&body).unwrap().is_empty());
        for (field, wrong) in [
            ("ok", json!(false)),
            ("car_key_type", json!("other")),
            ("car_key", json!("other")),
            ("settings_hash", json!("other")),
        ] {
            let mut bad = body.clone();
            bad[field] = wrong;
            assert!(read(&bad).is_none());
        }
        let entry = json!({
            "sample": 10, "value": 2, "count": 4, "share": 0.4,
            "top_values": [
                {"value": 3, "count": 4}, {"value": 2, "count": 4, "share": 0.4},
                {"value": 5, "count": 2}
            ]
        });
        body["popular_values"] = json!({
            "CruiseGapLevels": entry, "Unknown": entry, "SoundLanguageSetting": entry
        });
        let result = read(&body).unwrap();
        assert_eq!(result.len(), 1);
        let data = &result["CruiseGapLevels"];
        assert_eq!((data.sample, data.top_values.len()), (10, 2));
        assert_eq!(data.top_values[0].value, SettingValue::Number(2));
        for bad in [
            json!({"value": 2, "count": 4}),
            json!({"value": 3, "count": 5}),
            json!({"value": 3, "count": 4, "share": 0.5}),
            json!({"value": 3, "count": "4"}),
        ] {
            body["popular_values"]["CruiseGapLevels"]["top_values"][0] = bad;
            assert!(read(&body).unwrap().is_empty());
        }
    }
}
