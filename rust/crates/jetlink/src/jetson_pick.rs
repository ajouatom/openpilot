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
const LS2_FAILED_WARMUP: &str = "ls2-warmup-failed";

/// A failed first inference closes the transport. Do not loop on that engine
/// on the next connection. Keep the nested preference for an explicit retry.
pub(crate) fn springbok_warmup_failed(cache: &Path) -> std::io::Result<()> {
    fs::File::create(cache.join(FAILED_WARMUP))?.sync_all()
}

pub(crate) fn ls2_warmup_blocked(cache: &Path) -> std::io::Result<bool> {
    cache.join(LS2_FAILED_WARMUP).try_exists()
}

pub(crate) fn ls2_warmup_failed(cache: &Path) -> std::io::Result<()> {
    fs::File::create(cache.join(LS2_FAILED_WARMUP))?.sync_all()
}

/// A USB rejoin creates a new Client. Allow one health-triggered rejoin per
/// saved choice in this daemon, even if every new HELLO reports an error.
/// The web UI atomically replaces the preference on an explicit retry.
pub(crate) fn claim_ls2_rejoin(cache: &Path) -> bool {
    use std::{path::PathBuf, sync::Mutex, time::SystemTime};
    static LAST: Mutex<Option<(PathBuf, SystemTime)>> = Mutex::new(None);
    let path = cache.join(FILE);
    let Ok(modified) = fs::metadata(&path).and_then(|m| m.modified()) else {
        return false;
    };
    let Ok(mut last) = LAST.lock() else {
        return false;
    };
    let pick = (path, modified);
    if last.as_ref() == Some(&pick) {
        return false;
    }
    *last = Some(pick);
    true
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

pub const LS2_ID: &str = "ls2-nav-v2-a0";
pub const LS2_NAME: &str = "LS2 Nav v2 A0";
pub const LS2_SHA: &str = "27760d1f4b506c4003d8e9a3b802b5c7eb755762c723b09056dbf0f9ad4cc9f7";
pub(crate) const LS2_URL: &str = "https://lunabox.myqnapcloud.com/share.cgi?ssid=4548806a63b5447f9674e6365772b5b2&fid=4548806a63b5447f9674e6365772b5b2&open=normal&ep=";
pub(crate) const LS2_SPEC: &[u8] = include_bytes!("../data/ls2_nav_v2_a0.json");
const LS2_PREFERENCE: &str = "ls2-nav-v2-a0:";

pub(crate) fn ls2_spec() -> Result<ModelSpec, Error> {
    let spec = ModelSpec::parse(LS2_SPEC)?;
    if spec.sha256 != LS2_SHA
        || spec.nbytes != 793_583_033
        || !spec.stateful()
        || !spec.navigation()
        || spec.input_shapes.len() != 9
        || spec.output_shapes.len() != 4
        || spec.output_count()? != 18_469
        || spec.range("action")? != [2062, 2066]
        || spec.range("hidden_state")? != [2066, 18_450]
        || spec.range("pad")? != [18_450, 18_452]
        || spec.range("noo_aux")? != [18_452, 18_469]
    {
        return Err(Error::Contract("LS2 Nav v2 A0 source model contract"));
    }
    Ok(spec)
}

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

fn orin_peer(hello: &Value) -> bool {
    hello["carrot_host"] == "jetson"
        && hello["backend"] == "trt"
        && crate::physical::legacy_usb_peer(hello)
        && hello["device"]
            .as_str()
            .is_some_and(|device| device.to_ascii_lowercase().contains("orin"))
        && hello["stateful_v2"] == true
}

fn cached(hello: &Value, sha: &str) -> bool {
    hello["cached_models"]
        .as_array()
        .is_some_and(|models| models.iter().any(|value| value == sha))
}

pub(crate) fn springbok_cached_on_peer(hello: &Value) -> bool {
    orin_peer(hello) && cached(hello, SPRINGBOK_SHA)
}

pub(crate) fn ls2_cached_on_peer(hello: &Value) -> bool {
    !health_error(hello) && ls2_listed_on_peer(hello)
}

/// The plan is on the host, whatever the host's current health. The Jetson
/// reports `error` for 30 s after any engine failure, so an unhealthy HELLO
/// says nothing lasting about a plan its inventory still lists.
pub(crate) fn ls2_listed_on_peer(hello: &Value) -> bool {
    orin_peer(hello)
        && hello["carrot_boot_update_v1"] != true
        && hello["carrot_nav_u8_v1"] == true
        && cached(hello, LS2_SHA)
}

pub(crate) fn health_error(value: &Value) -> bool {
    value["severity"] == "error" || value["telemetry"]["carrot_health"]["severity"] == "error"
}

fn ready_usb(link: &Value) -> bool {
    link["state"] == "ready" && link["transport"] == "usb" && !health_error(link)
}

fn engine_error(error: &Value) -> Option<&'static str> {
    match error.as_str() {
        Some("orin_warmup_failed") => Some("orin_warmup_failed"),
        Some("orin_engine_timeout") => Some("orin_engine_timeout"),
        Some("orin_engine_rejected") => Some("orin_engine_rejected"),
        Some("orin_engine_unavailable") => Some("orin_engine_unavailable"),
        None if error.is_null() => None,
        _ => Some("orin_engine_error"),
    }
}

pub fn springbok_blocked_reason(link: &Value, parked: bool) -> Option<&'static str> {
    if !parked {
        return Some("orin_park_required");
    }
    if springbok_spec().is_err() {
        return Some("orin_contract_unverified");
    }
    if !ready_usb(link) || link["orin_springbok_cached"] != true {
        return Some("orin_engine_unavailable");
    }
    engine_error(&link["orin_springbok_error"])
}

pub fn ls2_blocked_reason(link: &Value, parked: bool) -> Option<&'static str> {
    if !parked {
        return Some("orin_park_required");
    }
    if ls2_spec().is_err() {
        return Some("orin_contract_unverified");
    }
    if !ready_usb(link) || link["orin_ls2_cached"] != true {
        return Some("orin_engine_unavailable");
    }
    // A warmup fault blocks automatic retries, but a parked user may explicitly
    // retry the cached engine after the previous model has recovered.
    let error = engine_error(&link["orin_ls2_error"]);
    let stage = &link["orin_ls2_stage"];
    if error == Some("orin_warmup_failed")
        && (stage.is_null() || stage == "ready" || stage == "failed")
    {
        return None;
    }
    error.or_else(|| (stage != "ready").then_some("orin_engine_unavailable"))
}

// Only LS2 wraps an existing Springbok choice. Upstream also stored a bare
// LS2 key, with no previous choice to restore beyond the packaged default.
fn before_ls2(value: &str) -> &str {
    if value == LS2_ID {
        return "default";
    }
    value.strip_prefix(LS2_PREFERENCE).unwrap_or(value)
}

fn before_springbok(value: &str) -> &str {
    let value = before_ls2(value);
    value.strip_prefix(SPRINGBOK_PREFERENCE).unwrap_or(value)
}

fn fallback_key(value: &str) -> &str {
    let value = before_springbok(value);
    value.strip_prefix(T6W5_PREFERENCE).unwrap_or(value)
}

fn check_preference(value: &str) -> Result<(), Error> {
    if matches!(fallback_key(value), "default" | "n16" | "n16-kr-v8") {
        Ok(())
    } else {
        Err(Error::Contract("unknown Orin model preference"))
    }
}

pub fn save_ls2(cache: &Path, link: &Value, parked: bool) -> Result<(), Error> {
    if let Some(reason) = ls2_blocked_reason(link, parked) {
        return Err(Error::Contract(reason));
    }
    store_ls2(cache)
}

// Inventory is not proof that TensorRT can load a plan. A separate explicit
// request queues validation and warmup. It never grants driving approval.
pub fn can_verify_ls2(link: &Value, parked: bool) -> bool {
    parked
        && ready_usb(link)
        && link["orin_ls2_cached"] == true
        && link["orin_ls2_stage"] == "cached"
        && link["orin_ls2_error"].is_null()
        && ls2_spec().is_ok()
}

pub fn request_ls2_verification(cache: &Path, link: &Value, parked: bool) -> Result<(), Error> {
    if !can_verify_ls2(link, parked) {
        return Err(Error::Contract(if parked {
            "orin_engine_unavailable"
        } else {
            "orin_park_required"
        }));
    }
    store_ls2(cache)
}

fn store_ls2(cache: &Path) -> Result<(), Error> {
    let saved = read_preference(cache)?;
    check_preference(&saved)?;
    let old = before_ls2(&saved);
    write_preference(cache, &format!("{LS2_PREFERENCE}{old}"))?;
    Ok(())
}

pub fn save_springbok(cache: &Path, link: &Value, parked: bool) -> Result<(), Error> {
    if let Some(reason) = springbok_blocked_reason(link, parked) {
        return Err(Error::Contract(reason));
    }
    let saved = read_preference(cache)?;
    check_preference(&saved)?;
    let old = before_springbok(&saved);
    write_preference(cache, &format!("{SPRINGBOK_PREFERENCE}{old}"))?;
    Ok(())
}

/// All choices come from one atomic read of orin-model. A concurrent web
/// selection must never mix a new primary with an unrelated fallback.
pub(crate) struct OrinChoices {
    pub ls2_requested: bool,
    pub ls2_warmup_failed: bool,
    pub ls2: Option<AppPick>,
    pub springbok_requested: bool,
    pub warmup_failed: bool,
    pub springbok: Option<AppPick>,
    pub t6w5: Option<AppPick>,
    pub fallback: Option<AppPick>,
}

pub(crate) fn choices(cache: &Path, hello: &Value, parked: bool) -> Result<OrinChoices, Error> {
    let saved = read_preference(cache)?;
    let ls2_requested = saved == LS2_ID || saved.starts_with(LS2_PREFERENCE);
    let springbok_requested = before_ls2(&saved).starts_with(SPRINGBOK_PREFERENCE);
    let t6w5_requested = before_springbok(&saved).starts_with(T6W5_PREFERENCE);
    let fallback = resolve_saved(&saved)?;
    let approved = if !parked && (ls2_requested || springbok_requested || t6w5_requested) {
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
    let ls2_warmup_failed = ls2_requested && ls2_warmup_blocked(cache)?;
    let ls2 = if ls2_requested && !ls2_warmup_failed && ls2_cached_on_peer(hello) {
        ls2_spec()
            .ok()
            .and_then(|spec| pinned(LS2_ID, LS2_NAME, spec))
    } else {
        None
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
    if (ls2_requested || springbok_requested)
        && !parked
        && ls2.is_none()
        && springbok.is_none()
        && t6w5.is_none()
    {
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
        ls2_requested,
        ls2_warmup_failed,
        ls2,
        springbok_requested,
        warmup_failed,
        springbok,
        t6w5,
        fallback,
    })
}

pub(crate) fn supports_v2(spec: &ModelSpec) -> bool {
    match spec.sha256.as_str() {
        LS2_SHA => ls2_spec().is_ok_and(|expected| same_contract(spec, &expected)),
        SPRINGBOK_SHA => springbok_spec().is_ok_and(|expected| same_contract(spec, &expected)),
        T6W5_SHA => t6w5_spec().is_ok_and(|expected| same_contract(spec, &expected)),
        N16_SHA | KR_V8_SHA => spec.stateful() && spec.navigation(),
        _ => false,
    }
}

fn read_preference(cache: &Path) -> std::io::Result<String> {
    match fs::read_to_string(cache.join(FILE)) {
        Ok(value) => Ok(value.trim().to_owned()),
        Err(e) if e.kind() == ErrorKind::NotFound => Ok("default".into()),
        Err(e) => Err(e),
    }
}

pub fn read(cache: &Path) -> std::io::Result<String> {
    read_preference(cache).map(|value| match value.split_once(':') {
        Some((LS2_ID, _)) => LS2_ID.into(),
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
        && cached(hello, T6W5_SHA)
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
    let fallback = fallback_key(&value);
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
    // Never clear a failed Springbok fallback just by selecting LS2 over it.
    if !before_ls2(value).starts_with(SPRINGBOK_PREFERENCE) {
        clear_failure(cache, FAILED_WARMUP)?;
    }
    clear_failure(cache, LS2_FAILED_WARMUP)
}

fn clear_failure(cache: &Path, marker: &str) -> std::io::Result<()> {
    match fs::remove_file(cache.join(marker)) {
        Err(e) if e.kind() == ErrorKind::NotFound => Ok(()),
        result => result,
    }
}

pub fn resolve(cache: &Path) -> Result<Option<AppPick>, Error> {
    resolve_saved(&read_preference(cache)?)
}

fn resolve_saved(preference: &str) -> Result<Option<AppPick>, Error> {
    let key = fallback_key(preference);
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

    fn ls2_link() -> Value {
        json!({"state":"ready", "transport":"usb", "orin_ls2_cached":true, "orin_ls2_stage":"ready",
            "orin_springbok_cached":true, "orin_t6w5_cached":true})
    }

    fn orin_hello() -> Value {
        json!({"carrot_host":"jetson", "protocol":2, "backend":"trt", "device":"NVIDIA Orin",
            "stateful_v2":true, "carrot_nav_u8_v1":true, "cached_models":[LS2_SHA, SPRINGBOK_SHA, T6W5_SHA]})
    }

    #[test]
    fn ls2_requires_a_healthy_parked_usb_cache_without_changing_the_saved_model_on_error() {
        let dir = tempfile::tempdir().unwrap();
        let cache = dir.path();
        save(cache, "n16-kr-v8").unwrap();
        assert!(save(cache, LS2_ID).is_err());
        assert!(save_ls2(cache, &ls2_link(), false).is_err());
        for (key, bad) in [
            ("state", json!("loading")),
            ("transport", json!("tcp")),
            ("severity", json!("error")),
            ("telemetry", json!({"carrot_health":{"severity":"error"}})),
            ("orin_ls2_cached", json!(false)),
            ("orin_ls2_error", json!("orin_engine_rejected")),
            ("orin_ls2_error", json!("unknown")),
            ("orin_ls2_stage", json!("cached")),
            ("orin_ls2_stage", Value::Null),
            ("orin_ls2_stage", json!("downloading")),
            ("orin_ls2_stage", json!("uploading")),
            ("orin_ls2_stage", json!("building")),
            ("orin_ls2_stage", json!("failed")),
        ] {
            let mut link = ls2_link();
            link[key] = bad;
            assert!(save_ls2(cache, &link, true).is_err(), "{key}");
        }
        assert_eq!(read(cache).unwrap(), "n16-kr-v8");
        assert!(!choices(cache, &orin_hello(), true).unwrap().ls2_requested);
        fs::write(cache.join(FILE), "future-model:n16").unwrap();
        assert!(save_ls2(cache, &ls2_link(), true).is_err());
        assert_eq!(read(cache).unwrap(), "future-model:n16");
    }

    #[test]
    fn ls2_needs_an_orin_with_the_navigation_and_stateful_capabilities() {
        let mut peer = orin_hello();
        assert!(ls2_cached_on_peer(&peer));
        peer["protocol"] = json!(3);
        assert!(ls2_cached_on_peer(&peer));
        for (key, bad) in [
            ("protocol", json!(1)),
            ("carrot_host", json!("android")),
            ("backend", json!("ort")),
            ("device", json!("NVIDIA RTX")),
            ("carrot_boot_update_v1", json!(true)),
            ("severity", json!("error")),
            ("telemetry", json!({"carrot_health":{"severity":"error"}})),
            ("stateful_v2", json!(false)),
            ("carrot_nav_u8_v1", Value::Null),
            ("cached_models", json!([SPRINGBOK_SHA, T6W5_SHA])),
        ] {
            let mut hello = peer.clone();
            hello[key] = bad;
            assert!(!ls2_cached_on_peer(&hello), "{key}");
        }
    }

    #[test]
    fn ls2_preserves_the_complete_fallback_chain_across_warmup_failure_and_retry() {
        let dir = tempfile::tempdir().unwrap();
        let cache = dir.path();
        let mut link = ls2_link();
        let hello = orin_hello();
        save(cache, "n16-kr-v8").unwrap();
        save_t6w5(cache, &link).unwrap();
        save_springbok(cache, &link, true).unwrap();
        let old = read_preference(cache).unwrap();
        save_ls2(cache, &link, true).unwrap();
        save_ls2(cache, &link, true).unwrap();
        assert_eq!(read(cache).unwrap(), LS2_ID);
        let saved = format!("{LS2_PREFERENCE}{old}");
        assert_eq!(read_preference(cache).unwrap(), saved);
        let picks = choices(cache, &hello, true).unwrap();
        assert!(picks.ls2_requested && picks.springbok_requested);
        assert_eq!(picks.ls2.unwrap().spec.sha256, LS2_SHA);
        assert_eq!(picks.springbok.unwrap().spec.sha256, SPRINGBOK_SHA);
        assert_eq!(picks.t6w5.unwrap().spec.sha256, T6W5_SHA);
        assert_eq!(picks.fallback.unwrap().spec.sha256, KR_V8_SHA);

        ls2_warmup_failed(cache).unwrap();
        let picks = choices(cache, &hello, true).unwrap();
        assert!(picks.ls2_warmup_failed && picks.ls2.is_none());
        assert!(picks.springbok.is_some() && picks.t6w5.is_some());
        assert_eq!(read_preference(cache).unwrap(), saved);
        link["orin_ls2_error"] = json!("orin_warmup_failed");
        link["orin_ls2_stage"] = json!("failed");
        assert!(save_ls2(cache, &link, false).is_err());
        assert!(choices(cache, &hello, true).unwrap().ls2.is_none());
        save_ls2(cache, &link, true).unwrap();
        assert!(choices(cache, &hello, true).unwrap().ls2.is_some());
        assert_eq!(read_preference(cache).unwrap(), saved);

        save_springbok(cache, &link, true).unwrap();
        assert_eq!(read_preference(cache).unwrap(), old);
        springbok_warmup_failed(cache).unwrap();
        save_ls2(cache, &link, true).unwrap();
        let picks = choices(cache, &hello, true).unwrap();
        assert!(picks.warmup_failed && picks.springbok.is_none() && picks.t6w5.is_some());
        save_t6w5(cache, &link).unwrap();
        assert_eq!(read_preference(cache).unwrap(), "n16-kr-t6w5:n16-kr-v8");
    }

    #[test]
    fn moving_ls2_reconnect_only_returns_the_loaded_and_approved_engine() {
        let dir = tempfile::tempdir().unwrap();
        let cache = dir.path();
        let link = ls2_link();
        let mut hello = orin_hello();
        save(cache, "n16-kr-v8").unwrap();
        save_t6w5(cache, &link).unwrap();
        save_springbok(cache, &link, true).unwrap();
        save_ls2(cache, &link, true).unwrap();
        for spec in [
            ls2_spec().unwrap(),
            springbok_spec().unwrap(),
            t6w5_spec().unwrap(),
            resolve(cache).unwrap().unwrap().spec,
        ] {
            hello["loaded"] = json!(spec.sha256);
            assert!(choices(cache, &hello, false).is_err());
            crate::selection::remember(cache, &spec).unwrap();
            let picks = choices(cache, &hello, false).unwrap();
            assert_eq!(picks.ls2.is_some(), spec.sha256 == LS2_SHA);
            assert_eq!(picks.springbok.is_some(), spec.sha256 == SPRINGBOK_SHA);
            assert_eq!(picks.t6w5.is_some(), spec.sha256 == T6W5_SHA);
        }
        let mut wrong = resolve(cache).unwrap().unwrap().spec;
        wrong.nbytes -= 1;
        fs::write(
            cache.join("selected.json"),
            serde_json::to_vec(&wrong).unwrap(),
        )
        .unwrap();
        assert!(choices(cache, &hello, false).is_err());
    }

    #[test]
    fn ls2_with_a_legacy_key_or_a_direct_fallback_keeps_the_same_road_guard() {
        for original in [LS2_ID, "default", "n16", "n16-kr-v8"] {
            let dir = tempfile::tempdir().unwrap();
            let cache = dir.path();
            fs::write(cache.join(FILE), format!("{original}\n")).unwrap();
            if original != LS2_ID {
                save_ls2(cache, &ls2_link(), true).unwrap();
            }
            let mut hello = orin_hello();
            let fallback = resolve(cache).unwrap().map_or_else(
                || ModelSpec::parse(crate::model_spec::LEGACY_JSON.as_bytes()).unwrap(),
                |pick| pick.spec,
            );
            hello["loaded"] = json!(fallback.sha256);
            assert!(choices(cache, &hello, false).is_err());
            crate::selection::remember(cache, &fallback).unwrap();
            let picks = choices(cache, &hello, false).unwrap();
            assert!(picks.ls2_requested && picks.ls2.is_none());
            assert_eq!(
                picks.fallback.is_none(),
                matches!(original, LS2_ID | "default")
            );
            assert!(choices(cache, &hello, true).unwrap().ls2.is_some());
            hello["loaded"] = json!(LS2_SHA);
            assert!(choices(cache, &hello, false).is_err());
            if original == LS2_ID {
                assert_eq!(
                    fs::read_to_string(cache.join(FILE)).unwrap(),
                    format!("{LS2_ID}\n")
                );
            }
        }
    }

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
