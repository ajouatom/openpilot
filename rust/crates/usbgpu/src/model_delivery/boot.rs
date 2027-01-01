//! Which external model this boot may use, from local files alone: the manager
//! waits for this. A missing or damaged file is fetched in the background, and
//! whether the model runs on this eGPU is found out by the load in modeld.
use super::{
    precompiled,
    status::{self, Phase, Values},
    Error,
};
use crate::model::{self, Manifest, Paths};

fn write(paths: &Paths, model: &Manifest, phase: Phase, detail: &str) -> Result<(), Error> {
    status::write(
        &paths.cache,
        phase,
        Values {
            model: Some(model),
            downloaded: Some(model.size),
            detail: Some(detail),
        },
        super::smoke::wall_time()?,
        None,
    )?;
    Ok(())
}

pub fn prepare(paths: &Paths) -> Result<bool, Error> {
    let Some(model) = model::selected_manifest(paths) else {
        return Ok(false);
    };
    let mut reason = String::new();
    let installed = match precompiled::verified(&model, &paths.cache, &paths.assets) {
        Ok(path) => path,
        Err(error) => {
            eprintln!("Precompiled eGPU model unavailable: {error}");
            reason = format!(": {error}");
            None
        }
    };
    let installed = installed.or_else(|| {
        if model.precompiled_only() {
            return None;
        }
        let path = model::local_compiled_path(paths, &model);
        crate::local_artifact::Package::open(&path, &paths.assets, Some(&model.sha256))
            .ok()
            .map(|_| path)
    });
    if let Some(path) = installed {
        let detail = if crate::local_artifact::is_local(&path) {
            "converted local run_policy model"
        } else {
            "downloaded precompiled model"
        };
        write(paths, &model, Phase::Compiled, detail)?;
        println!("eGPU model on this device: {} ({detail})", path.display());
        return Ok(true);
    }
    let detail = if model.precompiled_only() {
        "precompiled model unavailable; using internal model"
    } else {
        "converted native local run_policy package unavailable; using internal model"
    };
    write(paths, &model, Phase::Error, &format!("{detail}{reason}"))?;
    Ok(false)
}
