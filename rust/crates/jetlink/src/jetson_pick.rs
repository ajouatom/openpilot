//! A separate Orin preference: never sent in an Android/Mac HELLO.
use crate::{app_pick::AppPick, model_spec::ModelSpec, Error};
use serde_json::Value;
use std::{
    fs,
    io::{ErrorKind, Write},
    path::Path,
};

const FILE: &str = "orin-model";
const FAILED_WARMUP: &str = "springbok-warmup-failed";

/// A failed first inference closes the transport. Do not loop on that engine
/// on the next connection. Keep the nested preference for an explicit retry.
pub(crate) fn springbok_warmup_failed(cache: &Path) -> std::io::Result<()> {
    fs::File::create(cache.join(FAILED_WARMUP))?.sync_all()
}

pub const N16_SHA: &str = "01effc679eb46d6036ce0302673a87fe2dcfcc95a679daeeb929679e53c3647a";
pub const KR_V8_SHA: &str = "82c9330e32bee3909aff9bd34461c51c2b2b4f5434ec06721b2b3b6332a4392e";
pub const T6W5_ID: &str = "n16-kr-t6w5";
pub const T6W5_NAME: &str = "N16 KR T6w5";
pub const T6W5_SHA: &str = "2cfe2d7873b56a2b7b53b594a9d14fe51afffccdedf6a63dc566c6a25c7f219a";
const T6W5_BYTES: u64 = 817_151_022;
const T6W5_SPEC: &[u8] = include_bytes!("../../../../tools/jetlink/n16_kr_t6w5/spec.json");
const T6W5_PREFERENCE: &str = "n16-kr-t6w5:";

pub const SPRINGBOK_ID: &str = "springbok-1-0";
pub const SPRINGBOK_NAME: &str = "Springbok 1.0";
pub const SPRINGBOK_SHA: &str = "833d8f965c5db6dcfdf4ef6a5ac29e1470283b3e10bb6c0fd9094c3cca5b6432";
const SPRINGBOK_SPEC: &[u8] = include_bytes!("../../../../tools/jetlink/springbok/spec.json");
const SPRINGBOK_PREFERENCE: &str = "springbok-1-0:";

pub(crate) fn springbok_spec() -> Result<ModelSpec, Error> {
    let spec = ModelSpec::parse(SPRINGBOK_SPEC)?;
    if spec.sha256 != SPRINGBOK_SHA
        || spec.nbytes != 766_137_036
        || !spec.stateful()
        || spec.navigation()
        || spec.input_shapes.len() != 7
        || spec.output_shapes.len() != 4
        || spec.output_count()? != 18_452
        || spec.range("action")? != [2062, 2066]
        || spec.range("hidden_state")? != [2066, 18_450]
        || spec.range("pad")? != [18_450, 18_452]
    {
        return Err(Error::Contract("Springbok source model contract"));
    }
    Ok(spec)
}

pub(crate) fn springbok_cached_on_peer(hello: &Value) -> bool {
    hello["carrot_host"] == "jetson"
        && hello["backend"] == "trt"
        && crate::physical::legacy_usb_peer(hello)
        && hello["device"]
            .as_str()
            .is_some_and(|device| device.to_ascii_lowercase().contains("orin"))
        && hello["stateful_v2"] == true
        && hello["cached_models"]
            .as_array()
            .is_some_and(|models| models.iter().any(|sha| sha == SPRINGBOK_SHA))
}

pub fn springbok_blocked_reason(link: &Value, parked: bool) -> Option<&'static str> {
    if !parked {
        return Some("orin_park_required");
    }
    if springbok_spec().is_err() {
        return Some("orin_contract_unverified");
    }
    if link["state"] != "ready"
        || link["transport"] != "usb"
        || link["severity"] == "error"
        || link["telemetry"]["carrot_health"]["severity"] == "error"
        || link["orin_springbok_cached"] != true
    {
        return Some("orin_engine_unavailable");
    }
    match link["orin_springbok_error"].as_str() {
        Some("orin_warmup_failed") => Some("orin_warmup_failed"),
        Some("orin_engine_timeout") => Some("orin_engine_timeout"),
        Some("orin_engine_rejected") => Some("orin_engine_rejected"),
        Some("orin_engine_unavailable") => Some("orin_engine_unavailable"),
        None if link["orin_springbok_error"].is_null() => None,
        _ => Some("orin_engine_error"),
    }
}

// Springbok keeps the previous Orin choice, including the T6w5 user's V8 fallback.
fn previous(value: &str) -> &str {
    value.strip_prefix(SPRINGBOK_PREFERENCE).unwrap_or(value)
}

pub fn save_springbok(cache: &Path, link: &Value, parked: bool) -> Result<(), Error> {
    if let Some(reason) = springbok_blocked_reason(link, parked) {
        return Err(Error::Contract(reason));
    }
    let saved = read_preference(cache)?;
    let old = previous(&saved);
    if !matches!(
        old.strip_prefix(T6W5_PREFERENCE).unwrap_or(old),
        "default" | "n16" | "n16-kr-v8"
    ) {
        return Err(Error::Contract("unknown Orin model preference"));
    }
    write_preference(cache, &format!("{SPRINGBOK_PREFERENCE}{old}"))?;
    Ok(())
}

/// All three choices come from one atomic read of orin-model. A concurrent web
/// selection must never mix a new primary with an unrelated fallback.
pub(crate) struct OrinChoices {
    pub springbok_requested: bool,
    pub warmup_failed: bool,
    pub springbok: Option<AppPick>,
    pub t6w5: Option<AppPick>,
    pub fallback: Option<AppPick>,
}

pub(crate) fn choices(cache: &Path, hello: &Value, parked: bool) -> Result<OrinChoices, Error> {
    let saved = read_preference(cache)?;
    let springbok_requested = saved.starts_with(SPRINGBOK_PREFERENCE);
    let t6w5_requested = previous(&saved).starts_with(T6W5_PREFERENCE);
    let fallback = resolve_saved(&saved)?;
    let approved = if !parked && (springbok_requested || t6w5_requested) {
        crate::selection::approved(cache)?
    } else {
        None
    };
    let pinned = |id: &str, name: &str, spec: ModelSpec| {
        // On a moving reconnect only resume the exact already approved engine.
        if !parked
            && (hello["loaded"] != spec.sha256
                || !approved
                    .as_ref()
                    .is_some_and(|old| same_contract(old, &spec)))
        {
            return None;
        }
        Some(AppPick {
            model: id.into(),
            name: name.into(),
            url: String::new(),
            at: 1.,
            spec,
        })
    };
    let warmup_failed = springbok_requested && cache.join(FAILED_WARMUP).try_exists()?;
    let springbok = if springbok_requested && !warmup_failed && springbok_cached_on_peer(hello) {
        springbok_spec()
            .ok()
            .and_then(|spec| pinned(SPRINGBOK_ID, SPRINGBOK_NAME, spec))
    } else {
        None
    };
    let t6w5 = if t6w5_requested && t6w5_cached_on_peer(hello) {
        t6w5_spec()
            .ok()
            .and_then(|spec| pinned(T6W5_ID, T6W5_NAME, spec))
    } else {
        None
    };
    if springbok_requested && !parked && springbok.is_none() && t6w5.is_none() {
        // None means the packaged Cinque v2, not an arbitrary peer default.
        let legacy;
        let spec = match fallback.as_ref() {
            Some(pick) => &pick.spec,
            None => {
                legacy = ModelSpec::parse(crate::model_spec::LEGACY_JSON.as_bytes())?;
                &legacy
            }
        };
        if hello["loaded"] != spec.sha256
            || !approved
                .as_ref()
                .is_some_and(|old| same_contract(old, spec))
        {
            return Err(Error::Contract("park before changing the Orin model"));
        }
    }
    Ok(OrinChoices {
        springbok_requested,
        warmup_failed,
        springbok,
        t6w5,
        fallback,
    })
}

pub(crate) fn supports_v2(spec: &ModelSpec) -> bool {
    match spec.sha256.as_str() {
        SPRINGBOK_SHA => springbok_spec().is_ok_and(|expected| same_contract(spec, &expected)),
        T6W5_SHA => t6w5_spec().is_ok_and(|expected| same_contract(spec, &expected)),
        N16_SHA | KR_V8_SHA => spec.stateful() && spec.navigation(),
        _ => false,
    }
}

fn read_preference(cache: &Path) -> std::io::Result<String> {
    match fs::read_to_string(cache.join(FILE)) {
        Ok(value) => Ok(value),
        Err(e) if e.kind() == ErrorKind::NotFound => Ok("default".into()),
        Err(e) => Err(e),
    }
}

pub fn read(cache: &Path) -> std::io::Result<String> {
    read_preference(cache).map(|value| match value.split_once(':') {
        Some((SPRINGBOK_ID, _)) => SPRINGBOK_ID.into(),
        Some((T6W5_ID, _)) => T6W5_ID.into(),
        _ => value,
    })
}

pub fn save(cache: &Path, key: &str) -> std::io::Result<()> {
    if !matches!(key, "default" | "n16" | "n16-kr-v8") {
        return Err(std::io::Error::new(
            ErrorKind::InvalidInput,
            "unknown Orin model",
        ));
    }
    write_preference(cache, key)
}

pub(crate) fn t6w5_cached_on_peer(hello: &Value) -> bool {
    hello["carrot_host"] == "jetson"
        && hello["backend"] == "trt"
        && crate::physical::legacy_usb_peer(hello)
        && hello["stateful_v2"] == true
        && hello["carrot_nav_u8_v1"] == true
        && hello["cached_models"]
            .as_array()
            .is_some_and(|models| models.iter().any(|sha| sha == T6W5_SHA))
}

pub fn t6w5_blocked_reason(link: &Value) -> Option<&'static str> {
    if t6w5_spec().is_err() {
        Some("orin_contract_unverified")
    } else if !(link["state"] == "ready"
        && link["transport"] == "usb"
        && link["orin_t6w5_cached"] == true)
    {
        Some("orin_engine_unavailable")
    } else {
        [
            "orin_engine_rejected",
            "orin_engine_timeout",
            "orin_engine_error",
            "orin_engine_unavailable",
        ]
        .into_iter()
        .find(|reason| link["orin_t6w5_error"] == *reason)
    }
}

pub fn save_t6w5(cache: &Path, link: &Value) -> Result<(), Error> {
    if let Some(reason) = t6w5_blocked_reason(link) {
        return Err(Error::Contract(reason));
    }
    let value = read_preference(cache)?;
    let old = previous(&value);
    let fallback = old.strip_prefix(T6W5_PREFERENCE).unwrap_or(old);
    let fallback = match fallback {
        "default" | "n16" | "n16-kr-v8" => fallback,
        _ => "default",
    };
    write_preference(cache, &format!("{T6W5_PREFERENCE}{fallback}"))?;
    Ok(())
}

fn write_preference(cache: &Path, value: &str) -> std::io::Result<()> {
    fs::create_dir_all(cache)?;
    let mut file = tempfile::NamedTempFile::new_in(cache)?;
    file.write_all(value.as_bytes())?;
    file.as_file().sync_all()?;
    file.persist(cache.join(FILE))?;
    if !value.starts_with(SPRINGBOK_PREFERENCE) {
        match fs::remove_file(cache.join(FAILED_WARMUP)) {
            Ok(()) => (),
            Err(e) if e.kind() == ErrorKind::NotFound => (),
            Err(e) => return Err(e),
        }
    }
    Ok(())
}

pub fn resolve(cache: &Path) -> Result<Option<AppPick>, Error> {
    resolve_saved(&read_preference(cache)?)
}

fn resolve_saved(preference: &str) -> Result<Option<AppPick>, Error> {
    let old = previous(preference);
    let key = old.strip_prefix(T6W5_PREFERENCE).unwrap_or(old);
    let (name, url) = match key {
        "default" => return Ok(None),
        "n16" => ("N16 Nav", "https://upload.shind0.synology.me/models/comma4-big-nav-n16-96244b1f/big_driving_supercombo.onnx"),
        "n16-kr-v8" => ("N16 KR v8", ""),
        _ => return Err(Error::Contract("unknown Orin model preference")),
    };
    let mut spec = ModelSpec::parse(include_bytes!("../data/n16.json"))?;
    if key == "n16-kr-v8" {
        spec.sha256 = KR_V8_SHA.into();
    }
    Ok(Some(AppPick {
        model: key.into(),
        name: name.into(),
        url: url.into(),
        at: 1.,
        spec,
    }))
}

pub(crate) fn t6w5_spec() -> Result<ModelSpec, Error> {
    let spec = ModelSpec::parse(T6W5_SPEC)?;
    if spec.sha256 != T6W5_SHA
        || spec.nbytes != T6W5_BYTES
        || !spec.stateful()
        || !spec.navigation()
        || spec.output_count()? != 18_597
        || spec.range("noo_aux")? != [18_580, 18_597]
    {
        return Err(Error::Contract("N16 KR T6w5 source model contract"));
    }
    Ok(spec)
}

pub(crate) fn same_contract(spec: &ModelSpec, expected: &ModelSpec) -> bool {
    // Engine sidecars may encode full Python slices with a third null step.
    spec.sha256 == expected.sha256
        && spec.nbytes == expected.nbytes
        && spec.frame_skip == expected.frame_skip
        && spec.input_shapes == expected.input_shapes
        && spec.output_shapes == expected.output_shapes
        && spec.checkpoint == expected.checkpoint
        && spec.output_slices.len() == expected.output_slices.len()
        && expected
            .output_slices
            .keys()
            .all(|key| spec.range(key).ok() == expected.range(key).ok())
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn t6w5_selection_requires_a_ready_usb_cache_and_preserves_incumbent() {
        let cache = tempfile::tempdir().unwrap();
        let cache = cache.path();
        save(cache, "n16-kr-v8").unwrap();
        let mut link = json!({"state":"ready", "transport":"tcp", "orin_t6w5_cached":true});
        assert!(save_t6w5(cache, &link).is_err());
        assert_eq!(read(cache).unwrap(), "n16-kr-v8");
        link["transport"] = json!("usb");
        save_t6w5(cache, &link).unwrap();
        assert_eq!(read(cache).unwrap(), T6W5_ID);
        assert_eq!(resolve(cache).unwrap().unwrap().spec.sha256, KR_V8_SHA);

        let mut hello = json!({"carrot_host":"jetson", "protocol":2, "backend":"trt", "device":"Orin",
            "loaded":T6W5_SHA, "cached_models":[T6W5_SHA], "stateful_v2":true, "carrot_nav_u8_v1":true});
        assert!(choices(cache, &hello, false).unwrap().t6w5.is_none());
        let pick = choices(cache, &hello, true).unwrap().t6w5.unwrap();
        crate::selection::remember(cache, &pick.spec).unwrap();
        assert!(choices(cache, &hello, false).unwrap().t6w5.is_some());
        hello["carrot_nav_u8_v1"] = json!(false);
        assert!(choices(cache, &hello, true).unwrap().t6w5.is_none());

        save(cache, "n16-kr-v8").unwrap();
        assert_eq!(read(cache).unwrap(), "n16-kr-v8");
    }

    #[test]
    fn springbok_parked_only_preserves_t6w5_and_the_original_fallback() {
        let dir = tempfile::tempdir().unwrap();
        let cache = dir.path();
        let mut link = json!({"state":"ready", "transport":"usb", "orin_t6w5_cached":true});
        save(cache, "n16-kr-v8").unwrap();
        save_t6w5(cache, &link).unwrap();
        assert!(save_springbok(cache, &link, true).is_err());
        link["orin_springbok_cached"] = json!(true);
        assert!(save_springbok(cache, &link, false).is_err());
        link["orin_springbok_error"] = json!("orin_engine_rejected");
        assert!(save_springbok(cache, &link, true).is_err());
        assert_eq!(read(cache).unwrap(), T6W5_ID);
        link["orin_springbok_error"] = Value::Null;
        save_springbok(cache, &link, true).unwrap();
        save_springbok(cache, &link, true).unwrap();
        assert_eq!(read(cache).unwrap(), SPRINGBOK_ID);
        assert_eq!(resolve(cache).unwrap().unwrap().spec.sha256, KR_V8_SHA);
        let mut hello = json!({"carrot_host":"jetson", "protocol":2, "backend":"trt", "device":"Orin",
            "cached_models":[T6W5_SHA,SPRINGBOK_SHA], "stateful_v2":true, "carrot_nav_u8_v1":true});
        assert!(choices(cache, &hello, false).is_err());
        let pick = choices(cache, &hello, true).unwrap().springbok.unwrap();
        assert_eq!(pick.spec.sha256, SPRINGBOK_SHA);
        hello["loaded"] = json!(SPRINGBOK_SHA);
        assert!(choices(cache, &hello, false).is_err());
        crate::selection::remember(cache, &pick.spec).unwrap();
        assert!(choices(cache, &hello, false).unwrap().springbok.is_some());
        hello["loaded"] = json!(T6W5_SHA);
        assert!(choices(cache, &hello, false).is_err());
        assert!(crate::app_pick::write(cache, &pick).is_err());
        assert_eq!(
            choices(cache, &hello, true)
                .unwrap()
                .t6w5
                .unwrap()
                .spec
                .sha256,
            T6W5_SHA
        );
        for (key, bad) in [
            ("cached_models", json!([T6W5_SHA])),
            ("stateful_v2", json!(false)),
            ("carrot_host", json!("android")),
            ("device", json!("NVIDIA RTX")),
            ("backend", json!("ort")),
        ] {
            let old = hello[key].take();
            hello[key] = bad;
            assert!(choices(cache, &hello, true).unwrap().springbok.is_none());
            hello[key] = old;
        }
        save_t6w5(cache, &link).unwrap();
        assert_eq!(read_preference(cache).unwrap(), "n16-kr-t6w5:n16-kr-v8");
        assert!(choices(cache, &hello, true).unwrap().springbok.is_none());
    }

    #[test]
    fn springbok_requires_exact_feedback_contract_and_no_navigation() {
        let mut spec = springbok_spec().unwrap();
        assert_eq!(spec.packed_count(crate::wire::Version::V2).unwrap(), 12);
        assert!(!spec.navigation());
        spec.input_shapes
            .insert("state_feat_q".into(), vec![128, 16384, 1]);
        assert!(!supports_v2(&spec));
    }
}
