//! A separate Orin preference: never sent in an Android/Mac HELLO.
use crate::{app_pick::AppPick, model_spec::ModelSpec, Error};
use serde_json::Value;
use std::{
    fs,
    io::{ErrorKind, Write},
    path::Path,
};

const FILE: &str = "orin-model";
pub const N16_SHA: &str = "01effc679eb46d6036ce0302673a87fe2dcfcc95a679daeeb929679e53c3647a";
pub const KR_V8_SHA: &str = "82c9330e32bee3909aff9bd34461c51c2b2b4f5434ec06721b2b3b6332a4392e";
pub const T6W5_ID: &str = "n16-kr-t6w5";
pub const T6W5_NAME: &str = "N16 KR T6w5";
pub const T6W5_SHA: &str = "2cfe2d7873b56a2b7b53b594a9d14fe51afffccdedf6a63dc566c6a25c7f219a";
const T6W5_BYTES: u64 = 817_151_022;
const T6W5_SPEC: &[u8] = include_bytes!("../../../../tools/jetlink/n16_kr_t6w5/spec.json");
const T6W5_PREFERENCE: &str = "n16-kr-t6w5:";

pub(crate) fn supports_v2(spec: &ModelSpec) -> bool {
    match spec.sha256.as_str() {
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
    let fallback = value.strip_prefix(T6W5_PREFERENCE).unwrap_or(&value);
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
    Ok(())
}

pub fn resolve(cache: &Path) -> Result<Option<AppPick>, Error> {
    let preference = read_preference(cache)?;
    let key = preference
        .strip_prefix(T6W5_PREFERENCE)
        .unwrap_or(&preference);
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

pub(crate) fn t6w5_pick(
    cache: &Path,
    hello: &Value,
    parked: bool,
) -> Result<Option<AppPick>, Error> {
    if !read_preference(cache)?.starts_with(T6W5_PREFERENCE)
        || !t6w5_cached_on_peer(hello)
        || (!parked && hello["loaded"] != T6W5_SHA)
    {
        return Ok(None);
    }
    let Ok(spec) = t6w5_spec() else {
        return Ok(None);
    };
    if !parked && !crate::selection::approved(cache)?.is_some_and(|old| same_contract(&old, &spec))
    {
        return Ok(None);
    }
    Ok(Some(AppPick {
        model: T6W5_ID.into(),
        name: T6W5_NAME.into(),
        url: String::new(),
        at: 1.,
        spec,
    }))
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
        assert!(t6w5_pick(cache, &hello, false).unwrap().is_none());
        let pick = t6w5_pick(cache, &hello, true).unwrap().unwrap();
        crate::selection::remember(cache, &pick.spec).unwrap();
        assert!(t6w5_pick(cache, &hello, false).unwrap().is_some());
        hello["carrot_nav_u8_v1"] = json!(false);
        assert!(t6w5_pick(cache, &hello, true).unwrap().is_none());

        save(cache, "n16-kr-v8").unwrap();
        assert_eq!(read(cache).unwrap(), "n16-kr-v8");
    }
}
