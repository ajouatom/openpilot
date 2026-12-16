//! The pinned comma 1.0 Scarab export. Never infer identity from the recurrent
//! layout alone: several existing models have the same input names.
use super::{Bundle, Catalog, Kind};
use crate::{qcom::QcomBundle, Error};
use std::path::Path;

const GENERATION: &str = "14e4e049413b07714fac7a36bcd583c691d409587213c49380921e6aca658f5f";
const ONNX: &str = "962396e7909556af6a9c7bfb7ad6db01a8d2c8da0760379eb71efda004cb3548";
const CHECKPOINT: &str =
    "22843c35-4236-4971-bc3b-934fb0cddfc2/40960/b387361f-2abe-4fd3-b341-2f920dcd4aea/1";
const CAMERAS: [[u32; 2]; 2] = [[1928, 1208], [1344, 760]];

pub fn is_scarab(bundle: &Bundle) -> bool {
    let descriptor = &bundle.descriptor;
    descriptor.kind == Kind::Driving
        && bundle.backend == "qcom-cl"
        && descriptor.sources.get("onnx").map(String::as_str) == Some(ONNX)
        && descriptor.metadata.model_checkpoint == CHECKPOINT
}

impl Catalog {
    pub fn load_scarab(root: &Path) -> Result<Self, Error> {
        let catalog = Self::load(root)?;
        let generation = root.join(GENERATION);
        for camera in CAMERAS {
            let bundle = catalog.select(Kind::Driving, camera)?;
            // Catalog::load verified the index digest and both descriptors
            // against this exact generation, including the complete I/O layout.
            if bundle.directory.parent() != Some(generation.as_path()) || !is_scarab(bundle) {
                return Err(Error::Contract("Scarab pipeline identity"));
            }
        }
        Ok(catalog)
    }
}

/// Bind the executable bytes to the approved index again at point of use.
/// Opening and validating the binaries does not open a GPU device.
pub fn scarab_qcom(bundle: &Bundle) -> Result<QcomBundle, Error> {
    if !is_scarab(bundle) {
        return Err(Error::Contract("Scarab source identity"));
    }
    let parent = bundle
        .directory
        .parent()
        .ok_or(Error::Contract("Scarab directory"))?;
    let index = super::read_index(parent, GENERATION)?;
    let entry = index
        .bundles
        .iter()
        .find(|entry| {
            entry.kind == Kind::Driving
                && entry.camera == bundle.descriptor.camera
                && parent.join(&entry.directory) == bundle.directory
        })
        .ok_or(Error::Contract("Scarab camera"))?;
    let native = QcomBundle::load_verified(&bundle.directory, &entry.graph_sha256)?;
    native.validate_zeroed_states(&[
        ("state_img_q", 2 * 5 * 6 * 128 * 256),
        ("state_desire_q", 132 * 8 * 4),
        ("state_feat_q", 128 * 512 * 4),
    ])?;
    Ok(native)
}

pub fn scarab_available(root: &Path, verify_assets: bool) -> bool {
    if verify_assets {
        return Catalog::load_scarab(root).is_ok_and(|catalog| {
            catalog
                .bundles()
                .iter()
                .all(|bundle| scarab_qcom(bundle).is_ok())
        });
    }
    // Status is polled often. Avoid repeatedly hashing 150 MiB of weights.
    super::load_index(root).is_ok_and(|(dir, index)| {
        dir == root.join(GENERATION)
            && index.bundles.iter().all(|entry| {
                let base = dir.join(&entry.directory);
                ["pipeline.json", "graph.json", "weights.bin", "kernel-0.bin"]
                    .iter()
                    .all(|name| base.join(name).is_file())
            })
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn scarab_rejects_unpinned_and_partial_installs() {
        let dir = tempfile::tempdir().unwrap();
        let root = dir.path();
        for payload in [
            "{}",
            r#"{"version":1,"generation":"../driving-models"}"#,
            &format!(r#"{{"version":1,"generation":"{GENERATION}"}}"#),
        ] {
            std::fs::write(root.join("current.json"), payload).unwrap();
            assert!(!scarab_available(root, false));
            assert!(!scarab_available(root, true));
        }
    }

    #[test]
    fn scarab_validates_both_installed_cameras_without_opening_the_gpu() {
        let Some(root) = std::env::var_os("SCARAB_CATALOG") else {
            return;
        };
        let root = Path::new(&root);
        assert!(scarab_available(root, false));
        let catalog = Catalog::load_scarab(root).unwrap();
        for camera in CAMERAS {
            let bundle = catalog.select(Kind::Driving, camera).unwrap();
            let native = scarab_qcom(bundle).unwrap();
            assert_eq!(native.input_size("packed_npy_inputs"), Some(12 * 4));
            assert_eq!(native.output_size("model"), Some(2580 * 4));
            assert_eq!(native.input_size("navigation"), None);
            let slices = &bundle.descriptor.metadata.output_slices;
            assert_eq!(slices["action"], [2062, 2066]);
            assert_eq!(slices["hidden_state"], [2066, 2578]);
            assert!(!slices.contains_key("noo_aux"));
        }
    }
}
