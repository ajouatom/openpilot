//! The Modern onroad renderer (`openpilot/selfdrive/ui/onroad_native`): when it
//! may be used, how the display is lent to it and what happens when it fails.
//!
//! Ported from carrot-wip `selfdrive/ui/{renderer_select,native_host,
//! native_display,native_recorder}.py` (MIT). The library draws the road while
//! raylib waits; settings and dialogs take the display back. Comma 3/3X only:
//! the comma 4 screen is this branch's own.
//!
//! `CARROT_UI_RENDERER=legacy|native` wins over the `CarrotUiRenderer` setting.
//! The reason for a legacy screen is in the "onroad renderer" log lines.
mod display;
mod failures;
mod host;
#[expect(unsafe_code, reason = "C API of the onroad library and libdrm")]
mod library;
mod recorder;
pub use host::{Event, Host};
pub use recorder::{child as recorder_child, ARGUMENT as RECORDER_ARGUMENT};

use openpilot_logging::record::Level;
use sha2::{Digest, Sha256};
use std::path::{Path, PathBuf};

pub const PARAM: &str = "CarrotUiRenderer";
const ENV: &str = "CARROT_UI_RENDERER";
const WORKSPACE: &str = "openpilot/selfdrive/ui/onroad_native";
const LIBRARY: &str = "libcarrot_onroad.so";
const ABI: u32 = 3;

/// Why the Modern renderer is not used, or why it stopped.
#[derive(Debug, thiserror::Error)]
#[error("{0}")]
pub struct Failure(pub String);
type Result<T> = std::result::Result<T, Failure>;
fn failure(text: impl Into<String>) -> Failure {
    Failure(text.into())
}
fn log(level: Level, text: impl std::fmt::Display) {
    crate::logging::emit(level, format!("onroad renderer: {text}"));
}

fn forced() -> Option<bool> {
    std::env::var(ENV).ok().map(|value| value == "native")
}

/// The map panel over the driving view exists only on the legacy screen.
fn wanted(params: &openpilot_params::Params) -> Option<&'static str> {
    if let Some(native) = forced() {
        return native.then_some("env");
    }
    let number = |key| {
        params
            .get(key)
            .ok()
            .flatten()
            .and_then(|value| String::from_utf8(value).ok())
            .and_then(|value| value.trim().parse::<i64>().ok())
    };
    // carrot-wip defaults to 1; 0 here until a release carries the library.
    (number(PARAM).unwrap_or(0) == 1 && number("ShowNavMap").unwrap_or(0) == 0).then_some("param")
}

/// Load the renderer before raylib opens its window. None keeps the legacy screen.
pub fn load(
    root: &Path,
    device: &str,
    language: &str,
    params: &openpilot_params::Params,
) -> Option<Host> {
    if !matches!(device, "tici" | "tizi") {
        return None;
    }
    let source = wanted(params)?;
    let result = (|| {
        let mut failures = failures::Failures::new(params.directory(), forced().is_some());
        failures.begin()?;
        match find_library(root).and_then(|library| Host::new(root, &library, device, language)) {
            Ok(host) => Ok(host.with(failures)),
            Err(error) => {
                failures.finish();
                Err(error)
            }
        }
    })();
    match result {
        Ok(host) => {
            log(Level::Info, format!("native ({source})"));
            Some(host)
        }
        Err(error) => {
            log(
                Level::Warning,
                format!("legacy, {source} asked for native: {error}"),
            );
            None
        }
    }
}

/// The library shipped with this checkout, if it is whole.
fn find_library(root: &Path) -> Result<PathBuf> {
    let folder = root
        .join(WORKSPACE)
        .join("prebuilt")
        .join(std::env::consts::ARCH);
    let manifest: serde_json::Value = std::fs::read(folder.join("manifest.json"))
        .map_err(|error| failure(format!("no manifest: {error}")))
        .and_then(|bytes| {
            serde_json::from_slice(&bytes).map_err(|_| failure("unreadable manifest"))
        })?;
    if manifest["abi"].as_u64() != Some(u64::from(ABI)) {
        return Err(failure(format!("ABI {}, expected {ABI}", manifest["abi"])));
    }
    let assets = root.join(WORKSPACE).join("assets");
    let pictures = manifest["assets"]
        .as_array()
        .filter(|list| !list.is_empty())
        .ok_or_else(|| failure("no asset list"))?;
    for name in pictures {
        let name = name.as_str().ok_or_else(|| failure("no asset list"))?;
        if !assets.join(name).is_file() {
            return Err(failure(format!("missing asset {name}")));
        }
    }
    let library = folder.join(LIBRARY);
    let bytes =
        std::fs::read(&library).map_err(|error| failure(format!("no {LIBRARY}: {error}")))?;
    if manifest["files"][LIBRARY].as_str() != Some(format!("{:x}", Sha256::digest(bytes)).as_str())
    {
        return Err(failure(format!("{LIBRARY} does not match its manifest")));
    }
    Ok(library)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn a_library_is_used_only_when_it_matches_its_manifest() {
        let root = tempfile::tempdir().unwrap();
        let base = root.path().join(WORKSPACE);
        let folder = base.join("prebuilt").join(std::env::consts::ARCH);
        std::fs::create_dir_all(&folder).unwrap();
        std::fs::create_dir_all(base.join("assets")).unwrap();
        assert!(find_library(root.path()).is_err());
        std::fs::write(folder.join(LIBRARY), b"library").unwrap();
        std::fs::write(base.join("assets/font"), b"font").unwrap();
        let write = |abi: u32, digest: String| {
            let manifest =
                serde_json::json!({"abi": abi, "assets": ["font"], "files": {LIBRARY: digest}});
            std::fs::write(folder.join("manifest.json"), manifest.to_string()).unwrap();
        };
        let digest = format!("{:x}", Sha256::digest(b"library"));
        write(ABI, digest.clone());
        assert_eq!(find_library(root.path()).unwrap(), folder.join(LIBRARY));
        write(ABI + 1, digest.clone());
        assert!(find_library(root.path()).is_err());
        write(ABI, "0".repeat(64));
        assert!(find_library(root.path()).is_err());
        write(ABI, digest);
        std::fs::remove_file(base.join("assets/font")).unwrap();
        assert!(find_library(root.path()).is_err());
    }
    #[test]
    fn the_map_panel_keeps_the_legacy_screen() {
        let root = tempfile::tempdir().unwrap();
        let params = openpilot_params::Params::open(root.path(), "d").unwrap();
        assert_eq!(wanted(&params), None);
        params.put(PARAM, b"1").unwrap();
        assert_eq!(wanted(&params), Some("param"));
        params.put("ShowNavMap", b"1").unwrap();
        assert_eq!(wanted(&params), None);
        params.put("ShowNavMap", b"0").unwrap();
        params.put(PARAM, b"0").unwrap();
        assert_eq!(wanted(&params), None);
    }
}
