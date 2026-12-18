//! carrot's `common/jetson_model.py` on the comma: a Jetson runs the external
//! model picked in the model library (the eGPU and the Jetson share it, frozen
//! for this boot), and is told only the signed host release built for it.
use crate::{app_pick::AppPick, model_spec::ModelSpec, Error};
use openpilot_usbgpu::library::Library;
use serde_json::Value;
use std::path::PathBuf;

/// The catalog of the repository this process runs from: the manager starts
/// it there and sets OPENPILOT_BASEDIR.
pub fn library() -> Library {
    let root = std::env::var_os("OPENPILOT_BASEDIR")
        .map(PathBuf::from)
        .or_else(|| std::env::current_dir().ok())
        .unwrap_or_default();
    Library::for_runtime(&root)
}

fn catalog(error: openpilot_usbgpu::library::Error) -> Error {
    Error::Native(format!("model catalog: {error}"))
}

/// `read_spec` (`contracts.JETSON_SPEC`): the engine the comma asks a Jetson
/// for. `url` stays empty: carrot never uploads a model to a Jetson, which
/// installs it from its signed release.
pub fn pick(library: &Library) -> Result<AppPick, Error> {
    let key = library.effective_id().map_err(catalog)?;
    let spec = library.model_spec(&key).map_err(catalog)?;
    let spec = ModelSpec::parse(&serde_json::to_vec(&spec)?)?;
    let name = library.catalog().map_err(catalog)?[&key]["name"]
        .as_str()
        .unwrap_or(&key)
        .to_owned();
    Ok(AppPick {
        model: key,
        name,
        url: String::new(),
        at: 1.,
        spec,
    })
}

/// `selected_release`: the release named by this boot's catalog entry, only
/// when it carries that model (`matching_release`: sha256 and size).
pub fn selected_release(library: &Library) -> Option<Value> {
    let spec = pick(library).ok()?.spec;
    let entry = library.selected().ok()?;
    let path = library.directory.join(entry["jetson_release"].as_str()?);
    let manifest: Value = serde_json::from_slice(&std::fs::read(path).ok()?).ok()?;
    (manifest["model"]["sha256"] == spec.sha256.as_str()
        && manifest["model"]["size"] == spec.nbytes)
        .then_some(manifest)
}

/// The boot gate's `selected_release(..., required=True)`.
pub fn required_release(library: &Library) -> Result<Value, Error> {
    selected_release(library).ok_or(Error::Contract(
        "Selected Jetson model requires a matching signed host_release.json; release deployment is not configured",
    ))
}

/// This repository's catalog with its own model storage (no boot selection).
#[cfg(test)]
pub(crate) fn repository_library(storage: &std::path::Path) -> Library {
    Library {
        directory: PathBuf::from(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../../openpilot/selfdrive/modeld/model_catalog"
        )),
        storage: storage.to_owned(),
        boot_id_path: storage.join("boot_id"),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn boot(library: &Library, key: &str) {
        std::fs::write(&library.boot_id_path, "this-boot\n").unwrap();
        std::fs::write(
            library.storage.join("boot-selection.json"),
            serde_json::to_vec(&serde_json::json!({"boot":"this-boot","selected":key})).unwrap(),
        )
        .unwrap();
    }

    #[test]
    fn the_jetson_runs_n16_with_its_0cb67d46c_release_by_default() {
        let storage = tempfile::tempdir().unwrap();
        let library = repository_library(storage.path());
        let model = pick(&library).unwrap();
        assert_eq!(model.model, "n16");
        assert_eq!(model.name, "N16 Nav");
        assert_eq!(model.spec.sha256, crate::jetson_pick::N16_SHA);
        assert!(model.spec.navigation());
        let release = required_release(&library).unwrap();
        assert_eq!(
            release["source_commit"],
            "0cb67d46cc4ac448326cc9b272ebfebdc6fde797"
        );
        assert_eq!(release["model"]["size"], 814_591_107);
    }

    #[test]
    fn a_boot_selection_changes_the_model_and_its_release_together() {
        let storage = tempfile::tempdir().unwrap();
        let library = repository_library(storage.path());
        boot(&library, "light-speed");
        let model = pick(&library).unwrap();
        assert!(model.spec.stateful() && !model.spec.navigation());
        assert_eq!(
            selected_release(&library).unwrap()["source_commit"],
            "cda6a9f2bbb352edd28241eb7891ccc11f2c8fda"
        );
        // Flip Flop runs MD v3's graph and release on a host.
        boot(&library, "flip-flop");
        assert_eq!(
            selected_release(&library).unwrap()["model"]["sha256"],
            "35976b11be3904eb78e32f7dc55a6abf8e9433ac5aa391a1998f1e9ce001b199"
        );
        assert_eq!(
            pick(&library).unwrap().spec.sha256,
            "35976b11be3904eb78e32f7dc55a6abf8e9433ac5aa391a1998f1e9ce001b199"
        );
        // Another boot's selection is not this boot's.
        std::fs::write(&library.boot_id_path, "next-boot\n").unwrap();
        assert_eq!(pick(&library).unwrap().model, "n16");
    }

    #[test]
    fn a_release_for_another_model_is_never_sent() {
        let directory = tempfile::tempdir().unwrap();
        let storage = tempfile::tempdir().unwrap();
        std::fs::write(
            directory.path().join("catalog.json"),
            r#"{"n16":{"name":"N16 Nav","jetson_spec":"n16.json","jetson_release":"other.json"}}"#,
        )
        .unwrap();
        std::fs::write(
            directory.path().join("n16.json"),
            include_bytes!("../data/n16.json"),
        )
        .unwrap();
        // A signed release for another model: pin's host_release.json now
        // names N16 Nav itself, so its model is changed here.
        let mut other: serde_json::Value =
            serde_json::from_slice(include_bytes!("../data/host_release.json")).unwrap();
        other["model"]["sha256"] = serde_json::json!("0".repeat(64));
        std::fs::write(
            directory.path().join("other.json"),
            serde_json::to_vec(&other).unwrap(),
        )
        .unwrap();
        let library = Library {
            directory: directory.path().to_owned(),
            storage: storage.path().to_owned(),
            boot_id_path: storage.path().join("boot_id"),
        };
        assert!(selected_release(&library).is_none());
        assert!(required_release(&library).is_err());
        std::fs::remove_file(directory.path().join("other.json")).unwrap();
        assert!(required_release(&library).is_err());
    }
}
