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
pub const KR_V9_SHA: &str = "2cfe2d7873b56a2b7b53b594a9d14fe51afffccdedf6a63dc566c6a25c7f219a";
pub const LS2_NAV_V2_A0_SHA: &str =
    "27760d1f4b506c4003d8e9a3b802b5c7eb755762c723b09056dbf0f9ad4cc9f7";

pub const SPRINGBOK_ID: &str = "springbok-1-0";
pub const SPRINGBOK_NAME: &str = "Springbok 1.0";
pub const SPRINGBOK_SHA: &str = "833d8f965c5db6dcfdf4ef6a5ac29e1470283b3e10bb6c0fd9094c3cca5b6432";
const SPRINGBOK_SPEC: &[u8] = include_bytes!("../data/springbok.json");
const SPRINGBOK_PREFIX: &str = "springbok-1-0:";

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

pub(crate) fn unhealthy(peer: &Value) -> bool {
    let telemetry = &peer["telemetry"];
    let health = if telemetry["carrot_health"].is_object() {
        &telemetry["carrot_health"]
    } else {
        &peer["carrot_health"]
    };
    peer["severity"] == "error"
        || telemetry["severity"] == "error"
        || health["severity"] == "error"
        || health
            .get("age_s")
            .is_some_and(|age| !age.as_f64().is_some_and(|v| (0.0..3.0).contains(&v)))
}

pub fn springbok_available(link: &Value, parked: bool) -> bool {
    parked
        && link["transport"] == "usb"
        && link["state"] == "ready"
        && link["orin_springbok_cached"] == true
        && link["orin_health_hold"] != true
        && !unhealthy(link)
        && springbok_spec().is_ok()
}

struct OrinModel {
    key: &'static str,
    sha256: &'static str,
    name: &'static str,
    hud_name: &'static str,
    url: &'static str,
    spec_json: &'static [u8],
}

const MODELS: &[OrinModel] = &[
    OrinModel {
        key: "n16",
        sha256: N16_SHA,
        name: "N16 Nav",
        hud_name: "N16 Nav",
        url: "https://upload.shind0.synology.me/models/comma4-big-nav-n16-96244b1f/big_driving_supercombo.onnx",
        spec_json: include_bytes!("../data/n16.json"),
    },
    OrinModel {
        key: "n16-kr-v8",
        sha256: KR_V8_SHA,
        name: "N16 KR v8",
        hud_name: "N16 v8",
        url: "https://lunabox.myqnapcloud.com/share.cgi?ssid=457bbc977e3342c3bb6688927c638312&fid=457bbc977e3342c3bb6688927c638312&open=normal&ep=",
        spec_json: include_bytes!("../data/n16.json"),
    },
    OrinModel {
        key: "n16-kr-v9",
        sha256: KR_V9_SHA,
        name: "N16 KR v9",
        hud_name: "N16 v9",
        url: "https://lunabox.myqnapcloud.com/share.cgi?ssid=a23dac96ecbe45f5b3a3d7dbb420dd3f&fid=a23dac96ecbe45f5b3a3d7dbb420dd3f&open=normal&ep=",
        spec_json: include_bytes!("../data/n16_kr_v9.json"),
    },
    OrinModel {
        key: "ls2-nav-v2-a0",
        sha256: LS2_NAV_V2_A0_SHA,
        name: "LS2 Nav v2 A0",
        hud_name: "LS2N A0",
        url: "https://lunabox.myqnapcloud.com/share.cgi?ssid=4548806a63b5447f9674e6365772b5b2&fid=4548806a63b5447f9674e6365772b5b2&open=normal&ep=",
        spec_json: include_bytes!("../data/ls2_nav_v2_a0.json"),
    },
];

pub(crate) fn supports_v2(spec: &ModelSpec) -> bool {
    spec.stateful()
        && if spec.navigation() {
            MODELS.iter().any(|model| model.sha256 == spec.sha256)
        } else {
            spec.sha256 == SPRINGBOK_SHA
        }
}

pub fn model_name(sha256: &str) -> Option<&'static str> {
    if sha256.eq_ignore_ascii_case(SPRINGBOK_SHA) {
        return Some(SPRINGBOK_NAME);
    }
    MODELS
        .iter()
        .find(|model| model.sha256.eq_ignore_ascii_case(sha256))
        .map(|model| model.name)
}

pub fn hud_name(sha256: &str) -> Option<&'static str> {
    if sha256.eq_ignore_ascii_case(SPRINGBOK_SHA) {
        return Some("Springbok");
    }
    MODELS
        .iter()
        .find(|model| model.sha256.eq_ignore_ascii_case(sha256))
        .map(|model| model.hud_name)
}

fn preference(cache: &Path) -> std::io::Result<String> {
    match fs::read_to_string(cache.join(FILE)) {
        Ok(value) => {
            let trimmed = value.trim();
            Ok(if trimmed.is_empty() {
                "default".into()
            } else {
                trimmed.to_owned()
            })
        }
        Err(e) if e.kind() == ErrorKind::NotFound => Ok("default".into()),
        Err(e) => Err(e),
    }
}

pub fn read(cache: &Path) -> std::io::Result<String> {
    let key = preference(cache)?;
    Ok(if key.starts_with(SPRINGBOK_PREFIX) {
        SPRINGBOK_ID.into()
    } else {
        key
    })
}

/// Keep the previous NAS/default choice alongside the cache-only selection.
/// Neither the shared App pick nor the comma's internal model is changed.
pub fn save_springbok(cache: &Path, link: &Value, parked: bool) -> Result<(), Error> {
    if !springbok_available(link, parked) {
        return Err(Error::Contract(
            "Springbok requires a parked, ready USB Orin with a cached plan",
        ));
    }
    let previous = preference(cache)?;
    let fallback = previous.strip_prefix(SPRINGBOK_PREFIX).unwrap_or(&previous);
    resolve_key(fallback)?;
    store(cache, &format!("{SPRINGBOK_PREFIX}{fallback}"))?;
    Ok(())
}

pub fn save(cache: &Path, key: &str) -> std::io::Result<()> {
    if key != "default" && !MODELS.iter().any(|model| model.key == key) {
        return Err(std::io::Error::new(
            ErrorKind::InvalidInput,
            "unknown Orin model",
        ));
    }
    store(cache, key)
}

fn store(cache: &Path, key: &str) -> std::io::Result<()> {
    fs::create_dir_all(cache)?;
    let mut file = tempfile::NamedTempFile::new_in(cache)?;
    file.write_all(key.as_bytes())?;
    file.as_file().sync_all()?;
    file.persist(cache.join(FILE))?;
    fs::File::open(cache)?.sync_all()
}

pub fn resolve(cache: &Path) -> Result<Option<AppPick>, Error> {
    let key = preference(cache)?;
    resolve_key(key.strip_prefix(SPRINGBOK_PREFIX).unwrap_or(&key))
}

pub(crate) fn springbok_pick() -> Result<AppPick, Error> {
    Ok(AppPick {
        model: SPRINGBOK_ID.into(),
        name: SPRINGBOK_NAME.into(),
        url: String::new(),
        at: 1.,
        spec: springbok_spec()?,
    })
}

pub fn resolve_key(key: &str) -> Result<Option<AppPick>, Error> {
    if key == "default" {
        return Ok(None);
    }
    let model = MODELS
        .iter()
        .find(|model| model.key == key)
        .ok_or(Error::Contract("unknown Orin model preference"))?;
    let mut spec = ModelSpec::parse(model.spec_json)?;
    spec.sha256 = model.sha256.into();
    spec.validate()?;
    Ok(Some(AppPick {
        model: model.key.into(),
        name: model.name.into(),
        url: model.url.into(),
        at: 1.,
        spec,
    }))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{adapter::Adapter, wire::Version, Deadline};

    #[test]
    fn all_orin_models_validate_and_support_v2_and_noo_aux() {
        let cache = tempfile::tempdir().unwrap();
        assert_eq!(read(cache.path()).unwrap(), "default");
        assert!(resolve(cache.path()).unwrap().is_none());

        for model in MODELS {
            save(cache.path(), model.key).unwrap();
            assert_eq!(read(cache.path()).unwrap(), model.key);
            let pick = resolve(cache.path()).unwrap().unwrap();
            assert_eq!(pick.spec.sha256, model.sha256);
            assert!(pick.url.starts_with("https://"), "{}", model.key);
            assert!(supports_v2(&pick.spec), "{}", model.key);
            assert_eq!(
                pick.spec.packed_count(Version::V2).unwrap(),
                12 + crate::model_spec::NAVIGATION_FLOATS
            );
            assert_eq!(
                pick.spec.packed_count(Version::V3).unwrap(),
                12 + crate::model_spec::NAVIGATION_FLOATS
            );
            assert_eq!(model_name(model.sha256), Some(model.name));
            assert_eq!(hud_name(model.sha256), Some(model.hud_name));

            let mut adapter = Adapter::for_spec(&pick.spec).unwrap();
            let output = vec![0.01f32; pick.spec.output_count().unwrap()];
            let pred = adapter
                .parse(
                    &output,
                    Deadline::after(std::time::Duration::from_secs(1)).unwrap(),
                )
                .unwrap();
            let expect_noo = matches!(model.key, "n16-kr-v9" | "ls2-nav-v2-a0");
            assert_eq!(pred.noo_aux.is_some(), expect_noo, "{}", model.key);
        }

        assert!(save(cache.path(), "unknown-model").is_err());
    }
}
