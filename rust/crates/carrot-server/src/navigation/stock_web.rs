//! Snapshot selection for the stock web preview. mapsd removes the file on Off.
use std::{
    fs::File,
    io::{self, Read},
    path::Path,
    time::{Duration, SystemTime},
};

const MATCHING: &str = "route_match";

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
