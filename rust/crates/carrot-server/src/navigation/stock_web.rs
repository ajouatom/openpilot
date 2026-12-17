//! Snapshot selection for the stock web preview. mapsd removes the file on Off.
use std::{
    fs::File,
    io::{self, Read},
    path::Path,
    time::{Duration, SystemTime},
};

const MATCHING: &str = "route_match";

/// Use the same monotonic clock as mapsd. Re-reading the same frame never
/// gives it a new lease. Only send a background absent from this client.
pub(super) fn camera(
    meta: &[u8],
    bg: &[u8],
    cached: Option<&str>,
    now: f64,
) -> Option<serde_json::Value> {
    use base64::Engine;
    let mut value: serde_json::Value = serde_json::from_slice(meta).ok()?;
    let age = now - value.get("at")?.as_f64()?;
    if !(0. ..2.).contains(&age) {
        return None;
    }
    if Some(value.get("id")?.as_str()?) != cached {
        value["png"] = base64::engine::general_purpose::STANDARD.encode(bg).into();
    }
    let ttl = value
        .get("until")
        .and_then(|v| v.as_f64())
        .map_or(2. - age, |end| (end - now).min(2. - age));
    if ttl <= 0. {
        return None;
    }
    value["ttl"] = ((ttl * 1000.) as u32).into();
    Some(value)
}

pub(crate) fn read(path: &Path, max_age: Duration) -> Option<(String, Vec<u8>)> {
    let mut file = match File::open(path) {
        Ok(file) => file,
        Err(error) if error.kind() == io::ErrorKind::NotFound => return None,
        Err(_) => return Some((MATCHING.into(), Vec::new())),
    };
    // Read the age and content from the same atomic snapshot.
    let fresh = file
        .metadata()
        .and_then(|meta| meta.modified())
        .ok()
        .and_then(|modified| SystemTime::now().duration_since(modified).ok())
        .is_some_and(|age| age < max_age);
    let mut bytes = Vec::new();
    if file.read_to_end(&mut bytes).is_err() {
        return Some((MATCHING.into(), Vec::new()));
    }
    let Some(separator) = bytes.iter().position(|&byte| byte == b'\n') else {
        return Some((MATCHING.into(), Vec::new()));
    };
    match std::str::from_utf8(&bytes[..separator]) {
        Ok("ready") if fresh && bytes.len() > separator + 1 => {
            Some(("ready".into(), bytes.split_off(separator + 1)))
        }
        Ok("ready" | "") | Err(_) => Some((MATCHING.into(), Vec::new())),
        Ok(reason) => Some((reason.into(), Vec::new())),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::fs;

    #[test]
    fn atomic_layers_expire_and_reuse_only_the_identical_background() {
        use openpilot_mapsd::preview::follow_layers;
        let mut blob = br#"pngbg{"at":1.0,"id":"north"}"#.to_vec();
        blob.extend_from_slice(b"\x03\0\0\0\x02\0\0\0FOL1");
        let (still, bg, meta) = follow_layers(&blob).unwrap();
        assert_eq!(still, b"png");
        assert_eq!(bg, b"bg");
        assert_eq!(camera(meta, bg, None, 1.).unwrap()["png"], "Ymc=");
        let reuse = camera(meta, bg, Some("north"), 2.5).unwrap();
        assert_eq!(reuse["ttl"], 500);
        assert!(reuse.get("png").is_none());
        assert!(camera(meta, bg, None, 3.).is_none());
        assert!(camera(br#"{"id":"merge","at":1.0,"until":1.25}"#, bg, None, 1.3).is_none());
        assert!(camera(meta, bg, None, 0.9).is_none());
        assert!(follow_layers(b"FOL1").is_none());
        assert!(camera(b"not json", bg, None, 1.).is_none());
        let end = blob.len() - 8;
        blob[end] = 0xff;
        assert!(follow_layers(&blob).is_none());
    }

    #[test]
    fn a_slow_stock_render_never_selects_the_model_image() {
        let path = std::env::temp_dir().join(format!("carrot-stock-web-{}", std::process::id()));
        fs::write(&path, b"ready\npng").unwrap();
        assert_eq!(
            read(&path, Duration::from_secs(2)),
            Some(("ready".into(), b"png".to_vec()))
        );
        assert_eq!(read(&path, Duration::ZERO), Some((MATCHING.into(), vec![])));
        for reason in ["route_recalculating", "route_deviated", "route", MATCHING] {
            fs::write(&path, format!("{reason}\nprevious png")).unwrap();
            for age in [Duration::ZERO, Duration::from_secs(2)] {
                assert_eq!(read(&path, age), Some((reason.into(), vec![])));
            }
        }
        fs::write(&path, b"partial snapshot").unwrap();
        assert_eq!(read(&path, Duration::ZERO), Some((MATCHING.into(), vec![])));
        fs::remove_file(&path).unwrap();
        assert_eq!(read(&path, Duration::ZERO), None, "mapsd marked stock Off");
    }
}
