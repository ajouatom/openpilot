use super::{
    context::{Context, Reply},
    runner::{Completed, Failure},
};
use crate::Value;

/// The repository carrot-wip's factory reset points origin at
/// (dispatcher.py git_reset_repo_fetch).
const ORIGIN: &str = "https://github.com/ajouatom/openpilot.git";

pub(super) async fn fetch(context: &Context) -> Result<Reply, Failure> {
    // A *.lock left by a crashed git would block the steps below.
    let locks = ["find", ".git", "-type", "f", "-name", "*.lock", "-delete"];
    context.bounded(&locks.map(String::from), 10).await?;
    context.progress("configuring origin remote", 1, 4)?;
    let set = context
        .git(&["remote", "set-url", "origin", ORIGIN], 15, false)
        .await?;
    if set.code != 0 {
        context.append("origin not found, adding new remote\n")?;
        context
            .git(&["remote", "remove", "origin"], 10, false)
            .await?;
        let added = context
            .git(&["remote", "add", "origin", ORIGIN], 15, false)
            .await?;
        if added.code != 0 {
            context.append(&format!("failed to add origin: {}\n", added.output))?;
            return context.result(added, None);
        }
    }
    context.append(&format!("origin → {ORIGIN}\n"))?;
    let configured = context
        .git(&["remote", "set-branches", "origin", "*"], 15, false)
        .await?;
    if configured.code != 0 {
        return context.result(configured, None);
    }
    context.append("origin branches: *\n")?;
    context.progress("cleaning other remotes", 2, 4)?;
    let remotes = context.git(&["remote"], 10, false).await?;
    for name in foreign_remotes(&remotes.output) {
        context.append(&format!("removing remote: {name}\n"))?;
        context.git(&["remote", "remove", name], 10, false).await?;
    }
    // Rebuild origin/* so a ref broken by a power loss mid-fetch cannot block
    // the fetch; --force takes non-fast-forward updates.
    context.progress("git fetch origin --prune --force", 3, 4)?;
    context.git(&["pack-refs", "--all"], 20, false).await?;
    let refs = ["rm", "-rf", ".git/refs/remotes/origin"];
    context.bounded(&refs.map(String::from), 10).await?;
    let fetched = context
        .fetch_all(&["git", "fetch", "origin", "--prune", "--force"], 300)
        .await?;
    if fetched.code != 0 {
        return context.result(fetched, None);
    }
    context.progress("listing branches", 4, 4)?;
    let listed = context
        .git(
            &[
                "for-each-ref",
                "--format=%(refname:strip=3)",
                "refs/remotes/origin/",
            ],
            15,
            false,
        )
        .await?;
    if listed.code != 0 {
        return context.result(listed, None);
    }
    // Shallow clone: foreign refs are not fetched; list origin's branches from
    // the server.
    let listed = match context.shallow_remote_refs().await? {
        Some(server) if server.code != 0 => {
            context.append(&format!("{}\n", server.output))?;
            return context.result(server, None);
        }
        Some(server) => Completed {
            output: server
                .output
                .lines()
                .filter_map(|line| line.strip_prefix("origin/"))
                .collect::<Vec<_>>()
                .join("\n"),
            ..server
        },
        None => listed,
    };
    let branches: std::collections::BTreeSet<_> = listed
        .output
        .lines()
        .map(str::trim)
        .filter(|line| !line.is_empty() && *line != "HEAD")
        .collect();
    let output = fetched.output;
    context.append(&output)?;
    Ok(Reply::ok(Value::object([
        ("ok", Value::Bool(true)),
        (
            "summary_vars",
            Value::object([("count", Value::integer(branches.len()))]),
        ),
        (
            "branches",
            Value::Array(branches.iter().map(|branch| Value::text(branch)).collect()),
        ),
        ("out", Value::text(&output)),
        (
            "summary_key",
            Value::text("git_result_reset_repo_fetch_done"),
        ),
    ])))
}

/// `git remote` lines other than origin: the reset keeps origin only.
fn foreign_remotes(listed: &str) -> impl Iterator<Item = &str> {
    listed
        .lines()
        .map(str::trim)
        .filter(|name| !name.is_empty() && *name != "origin")
}

#[cfg(test)]
mod tests {
    #[test]
    fn the_reset_removes_every_remote_but_origin() {
        let listed = "origin\n fork \n\nupstream\n";
        let removed: Vec<_> = super::foreign_remotes(listed).collect();
        assert_eq!(removed, ["fork", "upstream"]);
    }
}
