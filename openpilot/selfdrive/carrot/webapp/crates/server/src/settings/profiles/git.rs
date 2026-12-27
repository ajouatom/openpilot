//! Keep the legacy on-disk fields. A missing Git snapshot must never block saving.
use carrot_platform::Params;
use carrot_protocol::profiles::ProfileGit;
use serde_json::{Map, Value, json, value::RawValue};

fn valid_branch(name: &str) -> bool {
    !matches!(name, "" | "HEAD" | "unknown")
        && name.len() <= 512
        && !name.contains(['~', '^', ':', '?', '*', '[', '\\'])
        && !name.contains("..")
        && !name.contains("@{")
        && !name.chars().any(|c| c.is_whitespace() || c.is_control())
        && name
            .split('/')
            .all(|s| !s.is_empty() && !s.starts_with('.'))
}

fn valid_commit(hash: &str) -> bool {
    (7..=64).contains(&hash.len()) && hash.bytes().all(|b| b.is_ascii_hexdigit())
}

pub(super) fn capture(params: &Params) -> Value {
    let mut meta = Map::new();
    if let Ok(Some(branch)) = params.system_text("GitBranch")
        && valid_branch(&branch)
    {
        meta.insert("branch".into(), Value::String(branch));
    }
    if let Some(commit) = params.popular_commit().filter(|s| valid_commit(s)) {
        meta.insert("commit_short".into(), json!(&commit[..7]));
        meta.insert("commit".into(), Value::String(commit));
    }
    if !meta.is_empty()
        && let Some((_, remote)) = params.popular_repo()
    {
        if let Some(commit) = meta.get("commit").and_then(Value::as_str) {
            meta.insert(
                "commit_url".into(),
                json!(format!("{remote}/commit/{commit}")),
            );
        }
        meta.insert("remote".into(), Value::String(remote));
    }
    Value::Object(meta)
}

pub(super) fn read(raw: &RawValue) -> Option<ProfileGit> {
    let meta: Value = serde_json::from_str(raw.get()).ok()?;
    let branch = meta["branch"].as_str().filter(|s| valid_branch(s));
    let commit = meta["commit"].as_str().filter(|s| valid_commit(s));
    if branch.is_none() && commit.is_none() {
        return None;
    }
    // Some old records have only a commit URL. Never forward the saved URL.
    let repo = meta["remote"]
        .as_str()
        .and_then(Params::public_repo)
        .or_else(|| {
            let (base, hash) = meta["commit_url"].as_str()?.rsplit_once("/commit/")?;
            if hash != commit? || !base.starts_with("https://github.com/") {
                return None;
            }
            Params::public_repo(base)
        });
    Some(ProfileGit {
        branch: branch.map(str::to_owned),
        commit: commit.map(str::to_owned),
        repository: repo.map(|(_, url)| url),
    })
}
