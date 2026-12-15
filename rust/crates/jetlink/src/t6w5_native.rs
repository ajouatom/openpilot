//! Shared admission for the web selector and comma's trusted native catalog.
use serde::Deserialize;
use sha2::{Digest, Sha256};
use std::{
    fs::{self, File},
    io::{self, Read},
    path::{Path, PathBuf},
};

pub const DIRECTORY: &str = "driving-models-n16-kr-t6w5";

struct Approval<'a> {
    generation: &'a str,
    graphs: &'a [([u32; 2], &'a str)],
}

// Release approvals bind on-device qualification to an immutable QCOM
// catalog index and the graph tested for each camera geometry.
const APPROVED: &[Approval<'_>] = &[];
const BUNDLE_MISSING: &str = "internal_bundle_unavailable";
const BUNDLE_MISMATCH: &str = "internal_bundle_mismatch";
const MAX_GRAPH: u64 = 64 * 1024 * 1024;
const MAX_JSON: u64 = 1024 * 1024;

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Pointer {
    version: u32,
    generation: String,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Index {
    version: u32,
    bundles: Vec<Entry>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Entry {
    kind: String,
    camera: [u32; 2],
    directory: String,
    graph_sha256: String,
    pipeline_sha256: String,
}

pub struct ApprovedCatalog {
    root: PathBuf,
    entries: Vec<Entry>,
}

pub fn approved_catalog(root: &Path) -> Result<ApprovedCatalog, &'static str> {
    check_catalog(root, APPROVED)
}

impl ApprovedCatalog {
    /// Return the approved graph digest for the selected bundle and camera.
    pub fn graph_sha256(&self, directory: &Path, camera: [u32; 2]) -> Option<&str> {
        self.entries
            .iter()
            .find(|entry| entry.camera == camera && self.root.join(&entry.directory) == directory)
            .map(|entry| entry.graph_sha256.as_str())
    }

    /// A web POST rechecks the actual files before changing the preference.
    pub fn verify_files(&self) -> Result<(), &'static str> {
        for entry in &self.entries {
            let directory = self.root.join(&entry.directory);
            for (name, sha, limit) in [
                ("graph.json", &entry.graph_sha256, MAX_GRAPH),
                ("pipeline.json", &entry.pipeline_sha256, MAX_JSON),
            ] {
                let file = File::open(directory.join(name)).map_err(|_| BUNDLE_MISSING)?;
                let mut digest = Sha256::new();
                let bytes = io::copy(&mut file.take(limit + 1), &mut digest)
                    .map_err(|_| BUNDLE_MISMATCH)?;
                if bytes > limit || format!("{:x}", digest.finalize()) != *sha {
                    return Err(BUNDLE_MISMATCH);
                }
            }
        }
        Ok(())
    }
}

fn read_limited(path: &Path, limit: u64) -> Result<Vec<u8>, &'static str> {
    let mut bytes = Vec::new();
    File::open(path)
        .map_err(|_| BUNDLE_MISSING)?
        .take(limit + 1)
        .read_to_end(&mut bytes)
        .map_err(|_| BUNDLE_MISMATCH)?;
    if bytes.len() as u64 > limit {
        return Err(BUNDLE_MISMATCH);
    }
    Ok(bytes)
}

fn check_catalog(root: &Path, approvals: &[Approval<'_>]) -> Result<ApprovedCatalog, &'static str> {
    if approvals.is_empty() {
        return Err("internal_qualification_pending");
    }
    let pointer: Pointer = serde_json::from_slice(&read_limited(&root.join("current.json"), 4096)?)
        .map_err(|_| BUNDLE_MISMATCH)?;
    let approval = approvals
        .iter()
        .find(|approval| approval.generation == pointer.generation)
        .filter(|_| pointer.version == 1)
        .ok_or("internal_generation_unapproved")?;
    let root = root.join(&pointer.generation);
    let bytes = read_limited(&root.join("index.json"), MAX_JSON)?;
    if format!("{:x}", Sha256::digest(&bytes)) != pointer.generation {
        return Err(BUNDLE_MISMATCH);
    }
    let index: Index = serde_json::from_slice(&bytes).map_err(|_| BUNDLE_MISMATCH)?;
    if index.version != 1
        || index.bundles.is_empty()
        || index.bundles.len() != approval.graphs.len()
    {
        return Err(BUNDLE_MISMATCH);
    }
    for (camera, sha) in approval.graphs {
        let entry = index
            .bundles
            .iter()
            .find(|entry| {
                entry.camera == *camera && entry.kind == "driving" && entry.graph_sha256 == *sha
            })
            .ok_or(BUNDLE_MISMATCH)?;
        if entry.directory.is_empty()
            || !entry
                .directory
                .bytes()
                .all(|byte| byte.is_ascii_alphanumeric() || byte == b'-')
        {
            return Err(BUNDLE_MISMATCH);
        }
        let directory = root.join(&entry.directory);
        if !["graph.json", "pipeline.json"].into_iter().all(|file| {
            fs::metadata(directory.join(file))
                .is_ok_and(|metadata| metadata.is_file() && metadata.len() > 0)
        }) {
            return Err(BUNDLE_MISSING);
        }
    }
    Ok(ApprovedCatalog {
        root,
        entries: index.bundles,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn native_admission_requires_approved_generation_and_intact_graph() {
        let temp = tempfile::tempdir().unwrap();
        let root = temp.path();
        let graph = b"test graph";
        let pipeline = b"test pipeline";
        let graph_sha = format!("{:x}", Sha256::digest(graph));
        let pipeline_sha = format!("{:x}", Sha256::digest(pipeline));
        let camera = [1928, 1208];
        let index = serde_json::to_vec(&json!({"version":1,"bundles":[{
            "kind":"driving", "camera":camera, "directory":"driving-1928x1208",
            "graph_sha256":graph_sha, "pipeline_sha256":pipeline_sha,
        }]}))
        .unwrap();
        let generation = format!("{:x}", Sha256::digest(&index));
        let path = root.join(&generation);
        let directory = path.join("driving-1928x1208");
        let approval = [Approval {
            generation: &generation,
            graphs: &[(camera, &graph_sha)],
        }];
        fs::create_dir_all(&directory).unwrap();
        fs::write(
            root.join("current.json"),
            json!({"version": 1, "generation": generation}).to_string(),
        )
        .unwrap();
        fs::write(path.join("index.json"), index).unwrap();
        fs::write(directory.join("graph.json"), graph).unwrap();
        fs::write(directory.join("pipeline.json"), pipeline).unwrap();

        assert_eq!(
            approved_catalog(root).err(),
            Some("internal_qualification_pending")
        );
        let catalog = check_catalog(root, &approval).unwrap();
        assert!(catalog.verify_files().is_ok());
        assert_eq!(
            catalog.graph_sha256(&directory, camera),
            Some(graph_sha.as_str())
        );
        assert_eq!(catalog.graph_sha256(&directory, [1344, 760]), None);
        assert_eq!(
            catalog.graph_sha256(&root.join("other/driving-1928x1208"), camera),
            None
        );

        fs::write(directory.join("graph.json"), b"wrong graph").unwrap();
        assert_eq!(catalog.verify_files(), Err(BUNDLE_MISMATCH));
        fs::write(
            root.join("current.json"),
            json!({"version": 1, "generation": "unapproved"}).to_string(),
        )
        .unwrap();
        assert_eq!(
            check_catalog(root, &approval).err(),
            Some("internal_generation_unapproved")
        );
    }
}
