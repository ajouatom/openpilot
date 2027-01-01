//! carrot's `common/jetson_model.py` on the comma: a Jetson runs the external
//! model picked in the model library (the eGPU and the Jetson share it, frozen
//! for this boot), and is told only the signed host release built for it.
use crate::{app_pick::AppPick, model_spec::ModelSpec, parallax::HEAD, Error};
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
    if let Some(profile) = library.parallax_profile().map_err(catalog)? {
        let spec = ModelSpec::parse(&std::fs::read(library.directory.join("parallax.json"))?)?;
        if profile["model"]["sha256"] != spec.sha256.as_str()
            || profile["model"]["size"] != spec.nbytes
        {
            return Err(Error::Contract(
                "Parallax profile and Jetson graph disagree",
            ));
        }
        let name = if library.noo_v8().map_err(catalog)? {
            "Springbock NOO v8 /"
        } else {
            "Springbock +"
        };
        return Ok(AppPick {
            model: key,
            name: format!("{name} Parallax {HEAD}"),
            url: String::new(),
            at: 1.,
            spec,
        });
    }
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

/// `selected_release`: this boot's Parallax profile, or the release named by
/// its catalog entry, only when it carries that model (`matching_release`:
/// sha256 and size).
pub fn selected_release(library: &Library) -> Option<Value> {
    let spec = pick(library).ok()?.spec;
    if let Some(profile) = library.parallax_profile().ok()? {
        return Some(profile);
    }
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

/// What the boot gate is told: the release above, or the one before it when the
/// Jetson (`running`, its `usb_source_commit`) has that one for the same model.
/// Both drive with this comma, and a Jetson without Internet could not change.
pub fn boot_release(library: &Library, running: &Value) -> Result<Value, Error> {
    let release = required_release(library)?;
    let previous = std::fs::read(library.directory.join("previous-releases.json"))
        .ok()
        .and_then(|bytes| serde_json::from_slice::<Vec<Value>>(&bytes).ok())
        .unwrap_or_default();
    // Both Parallax packages carry one model, so their old releases name their file.
    let kind = match library.parallax_profile().map_err(catalog)? {
        Some(_) if library.noo_v8().map_err(catalog)? => "noo-release.json".into(),
        Some(_) => "parallax-release.json".into(),
        None => Value::Null,
    };
    let old = previous.into_iter().find(|old| {
        old["source_commit"] == *running && old["model"] == release["model"] && old["for"] == kind
    });
    Ok(match old {
        Some(mut old) => {
            // Not part of the signed manifest.
            old.as_object_mut().map(|old| old.remove("for"));
            old
        }
        None => release,
    })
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
    fn the_jetson_runs_n16_with_its_99cb1af44_release_by_default() {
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
            "99cb1af44321e772f7f27ce32c61541dd0ac1adf"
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
            "5fa5f573bade5ca5bf68b97ca9c0559bb555af96"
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
    fn a_jetson_keeps_the_previous_release_of_the_same_model_only() {
        let storage = tempfile::tempdir().unwrap();
        let library = repository_library(storage.path());
        let previous = json(&library, "previous-releases.json");
        for key in [
            "n16",
            "flip-flop",
            "light-speed",
            "light-speed-2",
            "springbock",
        ] {
            boot(&library, key);
            let pin = required_release(&library).unwrap();
            for old in previous.as_array().unwrap() {
                let same = old["model"] == pin["model"];
                assert_eq!(
                    boot_release(&library, &old["source_commit"]).unwrap(),
                    if same { old.clone() } else { pin.clone() },
                    "{key}"
                );
            }
            assert!(previous
                .as_array()
                .unwrap()
                .iter()
                .any(|old| old["model"] == pin["model"]
                    && old["source_commit"] != pin["source_commit"]));
            for other in [Value::Null, "0".repeat(40).into()] {
                assert_eq!(boot_release(&library, &other).unwrap(), pin, "{key}");
            }
        }
    }

    #[test]
    fn a_jetson_keeps_the_previous_parallax_package_of_its_own_kind() {
        let storage = tempfile::tempdir().unwrap();
        let library = repository_library(storage.path());
        // The catalog with one more release of each package under the pin's head;
        // the repository lists none while the head has only its pinned release.
        let catalog = storage.path().join("catalog");
        std::fs::create_dir(&catalog).unwrap();
        for file in std::fs::read_dir(&library.directory).unwrap() {
            let file = file.unwrap();
            std::fs::copy(file.path(), catalog.join(file.file_name())).unwrap();
        }
        let mut previous = json(&library, "previous-releases.json");
        let packages = [
            ("springbock", "parallax-release.json"),
            ("springbock-noo-v8", "noo-release.json"),
        ];
        for (_, file) in packages {
            let mut old = json(&library, file);
            old["source_commit"] = file.into();
            old["for"] = file.into();
            previous.as_array_mut().unwrap().push(old);
        }
        std::fs::write(catalog.join("previous-releases.json"), previous.to_string()).unwrap();
        let library = Library {
            directory: catalog,
            ..library
        };
        for (key, file) in packages {
            let profile = json(&library, file);
            std::fs::write(&library.boot_id_path, "this-boot\n").unwrap();
            std::fs::write(
                library.storage.join("boot-selection.json"),
                serde_json::json!({"boot":"this-boot","selected":key,"parallax":profile})
                    .to_string(),
            )
            .unwrap();
            let mut kept = 0;
            for old in previous.as_array().unwrap() {
                let sent = boot_release(&library, &old["source_commit"]).unwrap();
                if old["for"] == file {
                    kept += 1;
                    assert_eq!(sent["source_commit"], old["source_commit"]);
                    assert!(sent.get("for").is_none());
                } else {
                    assert_eq!(sent, profile);
                }
            }
            assert_eq!(kept, 1, "{file}");
            // V4.4.6 packages do not answer V4.4.7: those Jetsons get the pin.
            for v446 in [
                "c1d1b1e1ea864080bd57352b8e09cdb9c7ebab62",
                "86b4c3c38bea15800ce4f252c42849629d7fecdf",
                "d2e5fe9b6e398183863ec79d096fdb7fc4d36809",
                "ef2c35be8355677584e9ecf5bb3771e648e64ac2",
            ] {
                assert_eq!(boot_release(&library, &v446.into()).unwrap(), profile);
            }
        }
    }

    fn json(library: &Library, name: &str) -> Value {
        serde_json::from_slice(&std::fs::read(library.directory.join(name)).unwrap()).unwrap()
    }

    #[test]
    fn without_a_profile_the_catalog_entry_alone_decides() {
        let storage = tempfile::tempdir().unwrap();
        let library = repository_library(storage.path());
        for (key, entry) in library.catalog().unwrap() {
            // Another model's Parallax package in the boot file changes nothing.
            for parallax in [Value::Null, json(&library, "parallax-release.json")] {
                if key == "springbock" && !parallax.is_null() {
                    continue;
                }
                boot(&library, &key);
                let path = library.storage.join("boot-selection.json");
                let mut value: Value =
                    serde_json::from_slice(&std::fs::read(&path).unwrap()).unwrap();
                value["parallax"] = parallax;
                std::fs::write(&path, value.to_string()).unwrap();
                let spec = json(&library, entry["jetson_spec"].as_str().unwrap());
                assert_eq!(
                    pick(&library).unwrap(),
                    AppPick {
                        model: key.clone(),
                        name: entry["name"].as_str().unwrap().into(),
                        url: String::new(),
                        at: 1.,
                        spec: ModelSpec::parse(spec.to_string().as_bytes()).unwrap(),
                    }
                );
                assert_eq!(
                    selected_release(&library),
                    Some(json(&library, entry["jetson_release"].as_str().unwrap()))
                );
            }
        }
    }

    #[test]
    fn a_boot_profile_sends_the_parallax_graph_and_its_own_release() {
        let storage = tempfile::tempdir().unwrap();
        let library = repository_library(storage.path());
        let graph = json(&library, "parallax.json");
        for (key, release, name) in [
            ("springbock", "parallax-release.json", "Springbock +"),
            ("springbock", "parallax-local.json", "Springbock +"),
            (
                "springbock-noo-v8",
                "noo-release.json",
                "Springbock NOO v8 /",
            ),
        ] {
            let release = json(&library, release);
            std::fs::write(&library.boot_id_path, "this-boot\n").unwrap();
            std::fs::write(
                library.storage.join("boot-selection.json"),
                serde_json::json!({"boot":"this-boot","selected":key,"parallax":release})
                    .to_string(),
            )
            .unwrap();
            let model = pick(&library).unwrap();
            assert_eq!(model.model, key);
            assert_eq!(model.name, format!("{name} Parallax {HEAD}"));
            assert_eq!(graph["sha256"], model.spec.sha256.as_str());
            assert_eq!(graph["nbytes"], model.spec.nbytes);
            assert_eq!(required_release(&library).unwrap(), release);
            assert_eq!(library.noo_v8().unwrap(), key == "springbock-noo-v8");
        }
        // The next boot froze no profile: Springbock runs alone again.
        boot(&library, "springbock");
        assert_eq!(pick(&library).unwrap().name, "Springbock");
        assert_eq!(
            required_release(&library).unwrap(),
            json(&library, "springbock-release.json")
        );
    }

    #[test]
    fn a_local_profile_for_another_graph_is_refused() {
        let directory = tempfile::tempdir().unwrap();
        let storage = tempfile::tempdir().unwrap();
        let mut library = repository_library(storage.path());
        for name in ["catalog.json", "parallax.json", "parallax-local.json"] {
            std::fs::copy(library.directory.join(name), directory.path().join(name)).unwrap();
        }
        library.directory = directory.path().to_owned();
        let mut local = json(&library, "parallax-local.json");
        local["model"]["size"] = serde_json::json!(1);
        std::fs::write(
            directory.path().join("parallax-local.json"),
            local.to_string(),
        )
        .unwrap();
        std::fs::write(&library.boot_id_path, "this-boot").unwrap();
        std::fs::write(
            library.storage.join("boot-selection.json"),
            serde_json::json!({"boot":"this-boot","selected":"springbock","parallax":local})
                .to_string(),
        )
        .unwrap();
        assert!(pick(&library).is_err());
        assert!(selected_release(&library).is_none());
        assert!(required_release(&library).is_err());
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
