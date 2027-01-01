use super::{
    archive, assets, catalog::Catalog, download_fallible, packaged, sha256, DownloadKind, Error,
    Event,
};
use crate::model::Manifest;
use std::{
    fs,
    io::Write,
    path::{Path, PathBuf},
};

fn marker(root: &Path, model: &Manifest) -> Result<Option<Catalog>, Error> {
    let bytes = match fs::read(root.join("installed.json")) {
        Ok(bytes) => bytes,
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => return Ok(None),
        Err(error) => return Err(error.into()),
    };
    let value: serde_json::Value = match serde_json::from_slice(&bytes) {
        Ok(value) => value,
        Err(_) => return Ok(None),
    };
    let Some(url) = value["catalog_url"].as_str() else {
        return Ok(None);
    };
    match Catalog::parse(&bytes, &model.sha256, url) {
        Ok(catalog) => Ok(Some(catalog)),
        Err(Error::Invalid(_) | Error::Json(_)) => Ok(None),
        Err(error) => Err(error),
    }
}

/// What runs the installed artifact: carrot's worker takes the pickle and its
/// pinned runtime alone; the native worker also needs its converted package.
fn package(catalog: &Catalog, assets: &Path) -> Result<(), Error> {
    if !catalog.generic {
        return Err(Error::Invalid(
            "native comma-run-model companions/runtime adapter unavailable".into(),
        ));
    }
    if !native_worker_forced() {
        return Ok(());
    }
    let package = assets::validate(assets, &catalog.pickle.sha256, catalog.pickle.size)?;
    if catalog.value["model_checkpoint"] != package.checkpoint {
        return Err(Error::Invalid(
            "native model checkpoint differs from precompiled catalog".into(),
        ));
    }
    Ok(())
}

pub fn catalog_url(model: &Manifest) -> Result<String, Error> {
    crate::model::resolve(&model.url, "precompiled.json")
        .map_err(|error| Error::Invalid(error.to_string()))
}

/// Check native readiness without treating a Python import as an execution provider.
pub fn installed(model: &Manifest, cache: &Path, assets: &Path) -> Result<Option<PathBuf>, Error> {
    let root = cache.join("precompiled").join(&model.sha256);
    let Some(catalog) = marker(&root, model)? else {
        // A native-package-only install would run the Rust native worker;
        // wait for carrot's artifacts instead unless that worker is forced.
        if native_worker_forced() {
            return packaged::installed(model, cache, assets);
        }
        return Ok(None);
    };
    if root.join("rejected").exists() {
        return Ok(None);
    }
    let path = root.join("model.pkl");
    if !path.is_file() || path.metadata()?.len() != catalog.pickle.size {
        return Ok(None);
    }
    let directory = format!("runtime-{}", &catalog.runtime.sha256[..16]);
    if catalog.value["runtime_directory"] != directory || !root.join(&directory).is_dir() {
        return Ok(None);
    }
    package(&catalog, assets)?;
    Ok(Some(path))
}

/// `installed`, once its files still have the hashes they were downloaded with.
/// A damaged install stops being one: `installed` compares sizes only, and
/// modeld would load it before the next download replaces it.
pub fn verified(model: &Manifest, cache: &Path, assets: &Path) -> Result<Option<PathBuf>, Error> {
    let Some(existing) = installed(model, cache, assets)? else {
        return Ok(None);
    };
    let root = existing
        .parent()
        .ok_or_else(|| Error::Invalid("installed model has no directory".into()))?;
    match marker(root, model)? {
        Some(catalog) => {
            let intact = |path: &Path, digest: &str| sha256(path).is_ok_and(|sha| sha == digest);
            if intact(&existing, &catalog.pickle.sha256)
                && intact(&root.join("runtime.tar.gz"), &catalog.runtime.sha256)
            {
                return Ok(Some(existing));
            }
            fs::remove_file(root.join("installed.json"))?;
            Ok(None)
        }
        None if native_worker_forced() => packaged::ensure(model, cache, assets),
        // A native-package install has no carrot runtime: install carrot's
        // artifacts so its own worker runs the model (client::python_worker).
        None => Ok(None),
    }
}

/// Install the original catalog's verified artifacts plus existing native companions.
/// Missing native support retains downloaded data and leaves the internal model selected.
pub fn ensure(
    catalog_agent: &ureq::Agent,
    artifact_agent: &ureq::Agent,
    model: &Manifest,
    cache: &Path,
    assets: &Path,
    progress: &mut impl FnMut(u64, u64),
) -> Result<Option<PathBuf>, Error> {
    ensure_fallible(
        catalog_agent,
        artifact_agent,
        model,
        cache,
        assets,
        &mut |done, total| {
            progress(done, total);
            Ok(())
        },
    )
}

pub fn ensure_fallible(
    catalog_agent: &ureq::Agent,
    artifact_agent: &ureq::Agent,
    model: &Manifest,
    cache: &Path,
    assets: &Path,
    progress: &mut impl FnMut(u64, u64) -> Result<(), Error>,
) -> Result<Option<PathBuf>, Error> {
    let native = native_worker_forced();
    if let Some(existing) = verified(model, cache, assets)? {
        return Ok(Some(existing));
    }
    if native && packaged::present(assets, model)? {
        return packaged::ensure(model, cache, assets);
    }
    ensure_original(
        catalog_agent,
        artifact_agent,
        model,
        cache,
        assets,
        progress,
    )
}

/// USBGPU_NATIVE_WORKER=1 keeps the Rust native eGPU runtime and its packages.
pub(crate) fn native_worker_forced() -> bool {
    std::env::var_os("USBGPU_NATIVE_WORKER").is_some_and(|value| value == "1")
}

/// carrot's precompiled.json artifacts: model.pkl, the pinned tinygrad runtime
/// and installed.json, exactly as carrot-wip installs them.
fn ensure_original(
    catalog_agent: &ureq::Agent,
    artifact_agent: &ureq::Agent,
    model: &Manifest,
    cache: &Path,
    assets: &Path,
    progress: &mut impl FnMut(u64, u64) -> Result<(), Error>,
) -> Result<Option<PathBuf>, Error> {
    let url = catalog_url(model)?;
    let catalog = Catalog::fetch(catalog_agent, &model.sha256, url.as_str())?;
    let root = cache.join("precompiled").join(&model.sha256);
    let rejected = root.join("rejected");
    if rejected.is_file() && fs::read_to_string(&rejected)? == catalog.pickle.sha256 {
        let boot = super::failure::boot_identity();
        // A person's request goes first, so it never stays behind for later.
        if !super::failure::consume_retry_request(
            &root,
            &catalog.pickle.sha256,
            &catalog.runtime.sha256,
            &boot,
        ) && !super::failure::retry_rejection(&root, &catalog.pickle.sha256, &boot)
        {
            return Ok(None);
        }
        match fs::remove_file(root.join("boot_validation.json")) {
            Ok(()) => {}
            Err(error) if error.kind() == std::io::ErrorKind::NotFound => {}
            Err(error) => return Err(error.into()),
        }
    }
    fs::create_dir_all(&root)?;
    let path = root.join("model.pkl");
    let original = cache.join(model.cache_filename());
    if catalog.generic
        && !path.exists()
        && original.is_file()
        && original.metadata()?.len() == catalog.pickle.size
        && sha256(&original)? == model.sha256
    {
        if let Err(link_error) = fs::hard_link(&original, &path) {
            eprintln!(
                "optional model hard link unavailable; copying verified artifact: {link_error}"
            );
            fs::copy(&original, &path)?;
        }
    }
    for (artifact, target) in [
        (&catalog.pickle, path.clone()),
        (&catalog.runtime, root.join("runtime.tar.gz")),
    ] {
        let mut observe = |event| match event {
            Event::Progress { downloaded, total } if target == path => progress(downloaded, total),
            Event::Progress { .. } | Event::Verifying => Ok(()),
        };
        download_fallible(
            artifact_agent,
            &artifact.url,
            &target,
            artifact.size,
            &artifact.sha256,
            DownloadKind::Precompiled,
            &mut observe,
        )?;
    }
    let directory = format!("runtime-{}", &catalog.runtime.sha256[..16]);
    archive::install(&root.join("runtime.tar.gz"), &root.join(&directory))?;
    package(&catalog, assets)?;
    let mut value = catalog.value;
    value["runtime_directory"] = serde_json::json!(directory);
    value["catalog_url"] = serde_json::json!(url.as_str());
    let mut staging = tempfile::Builder::new()
        .prefix(".installed-")
        .tempfile_in(&root)?;
    serde_json::to_writer_pretty(&mut staging, &value)?;
    staging.flush()?;
    staging.as_file().sync_all()?;
    staging
        .persist(root.join("installed.json"))
        .map_err(|error| error.error)?;
    match fs::remove_file(rejected) {
        Ok(()) => {}
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => {}
        Err(error) => return Err(error.into()),
    }
    Ok(Some(path))
}

#[cfg(test)]
pub(super) mod tests {
    use super::*;

    /// carrot's installed files for `model`, empty but of the right size.
    pub fn install(cache: &Path, model: &Manifest) -> PathBuf {
        let directory = cache.join("precompiled").join(&model.sha256);
        fs::create_dir_all(directory.join("runtime-f0660608e381557a")).unwrap();
        let artifact = |size| serde_json::json!({"url":"file","size":size,"sha256":model.sha256});
        let mut value = serde_json::json!({
            "protocol": 1, "format": "comma-generic-onnx", "gpu_arch": "gfx1200",
            "serialization": "persistent-buffer-v1", "frame_skip": 4,
            "camera_resolutions": [[1928, 1208], [1344, 760]],
            "model_sha256": model.sha256, "pickle": artifact(model.size), "runtime": artifact(1),
            "catalog_url": catalog_url(model).unwrap(),
            "runtime_directory": "runtime-f0660608e381557a",
        });
        value["runtime"]["sha256"] =
            "f0660608e381557aa51103b8cc4c3058826caac87da707f9c830a2bd6e3cd5bf".into();
        fs::write(directory.join("installed.json"), value.to_string()).unwrap();
        let path = directory.join("model.pkl");
        fs::File::create(&path)
            .unwrap()
            .set_len(model.size)
            .unwrap();
        path
    }

    #[test]
    fn every_selectable_model_is_ready_from_carrots_own_files() {
        let repo = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../..");
        let library = crate::library::Library::for_runtime(&repo);
        let root = tempfile::tempdir().unwrap();
        for (key, entry) in library.available().unwrap() {
            let model: Manifest = serde_json::from_value(entry["egpu"].clone()).unwrap();
            let path = install(root.path(), &model);
            // No native package in this tree's assets directory, as for Springbock.
            let assets = root.path().join("usbgpu-assets");
            let ready = installed(&model, root.path(), &assets).unwrap();
            assert_eq!(ready.as_ref(), Some(&path), "{key}");
            crate::worker_artifact::bind(&path, &assets).unwrap_or_else(|e| panic!("{key}: {e}"));
        }
    }

    /// An installed five-byte model with its real hashes; nobody answers at its
    /// addresses.
    pub fn small(cache: &Path) -> (Manifest, PathBuf) {
        fs::create_dir_all(cache).unwrap();
        let digest = |bytes: &str| {
            let path = cache.join("bytes");
            fs::write(&path, bytes).unwrap();
            sha256(&path).unwrap()
        };
        let (pickle, runtime) = (digest("model"), digest("archive"));
        let model: Manifest = serde_json::from_value(serde_json::json!({
            "model_id": "test", "filename": "test.pkl", "size": 5, "sha256": pickle,
            "url": "https://127.0.0.1:1/test/test.pkl",
        }))
        .unwrap();
        let directory = cache.join("precompiled").join(&pickle);
        let folder = format!("runtime-{}", &runtime[..16]);
        fs::create_dir_all(directory.join(&folder)).unwrap();
        fs::write(directory.join("model.pkl"), "model").unwrap();
        fs::write(directory.join("runtime.tar.gz"), "archive").unwrap();
        let value = serde_json::json!({
            "protocol": 1, "format": "comma-generic-onnx", "gpu_arch": "gfx1200",
            "serialization": "persistent-buffer-v1", "frame_skip": 4,
            "camera_resolutions": [[1928, 1208], [1344, 760]], "model_sha256": pickle,
            "pickle": {"url": "test.pkl", "size": 5, "sha256": pickle},
            "runtime": {"url": "runtime.tar.gz", "size": 7, "sha256": runtime},
            "catalog_url": catalog_url(&model).unwrap(), "runtime_directory": folder,
        });
        fs::write(directory.join("installed.json"), value.to_string()).unwrap();
        (model, directory.join("model.pkl"))
    }

    #[test]
    fn a_damaged_install_is_not_loaded_while_there_is_no_network() {
        let root = tempfile::tempdir().unwrap();
        let cache = root.path().join("cache");
        let (model, path) = small(&cache);
        let ready = |check: fn(&Manifest, &Path, &Path) -> Result<Option<PathBuf>, Error>| {
            check(&model, &cache, root.path()).unwrap().is_some()
        };
        assert!(ready(verified) && ready(installed));
        // The same size with other bytes, as after a power cut.
        fs::write(path, "mXdel").unwrap();
        assert!(ready(installed), "the size alone shows nothing");
        assert!(!ready(verified));
        assert!(!ready(installed), "modeld would load it");
    }
}
