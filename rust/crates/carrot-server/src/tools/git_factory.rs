use super::{
    context::{Context, Reply},
    runner::Failure,
};
use crate::Value;

/// The repository carrot-wip's factory reset points origin at
/// (dispatcher.py git_reset_repo_fetch).
const ORIGIN: &str = "https://github.com/ajouatom/openpilot.git";

/// The branches to choose from (`git_reset_repo_fetch`). Both web pages ask for
/// them before the driver has chosen one, so nothing changes here: `configure`
/// does that once a branch is chosen.
pub(super) async fn branches(context: &Context) -> Result<Reply, Failure> {
    context.progress("git ls-remote --heads", 1, 1)?;
    let branches = match context.branches_at(ORIGIN).await? {
        Ok(branches) => branches,
        Err(message) => {
            context.append(&format!("{message}\n"))?;
            return Ok(context.invalid(&message, ""));
        }
    };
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
        (
            "summary_key",
            Value::text("git_result_reset_repo_fetch_done"),
        ),
    ])))
}

/// Makes ORIGIN the only remote, for a branch that it has.
pub(super) async fn configure(context: &Context, branch: &str) -> Result<Option<Reply>, Failure> {
    match context.branches_at(ORIGIN).await? {
        Ok(branches) if branches.iter().any(|name| name == branch) => {}
        Ok(_) => {
            return Ok(Some(
                context.invalid("Selected branch no longer available", ""),
            ))
        }
        Err(message) => return Ok(Some(context.invalid(&message, ""))),
    }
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
            return context.result(added, None).map(Some);
        }
    }
    context.append(&format!("origin → {ORIGIN}\n"))?;
    let configured = context
        .git(&["remote", "set-branches", "origin", "*"], 15, false)
        .await?;
    if configured.code != 0 {
        return context.result(configured, None).map(Some);
    }
    context.append("origin branches: *\n")?;
    context.progress("cleaning other remotes", 2, 4)?;
    let remotes = context.git(&["remote"], 10, false).await?;
    for name in foreign_remotes(&remotes.output) {
        context.append(&format!("removing remote: {name}\n"))?;
        context.git(&["remote", "remove", name], 10, false).await?;
    }
    // Rebuild origin/* so a ref broken by a power loss mid-fetch cannot block
    // the fetch.
    context.progress("git fetch origin", 3, 4)?;
    context.git(&["pack-refs", "--all"], 20, false).await?;
    let refs = ["rm", "-rf", ".git/refs/remotes/origin"];
    context.bounded(&refs.map(String::from), 10).await?;
    Ok(None)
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
    use super::ORIGIN;
    use crate::{
        tools::{
            config::{Config, Paths},
            service::Service,
        },
        Value,
    };
    use std::{os::unix::fs::PermissionsExt, path::Path, process::Command};

    #[test]
    fn the_reset_removes_every_remote_but_origin() {
        let listed = "origin\n fork \n\nupstream\n";
        let removed: Vec<_> = super::foreign_remotes(listed).collect();
        assert_eq!(removed, ["fork", "upstream"]);
    }

    fn git(repository: &Path, args: &[&str]) -> String {
        let output = Command::new("git")
            .current_dir(repository)
            .args(["-c", "user.name=t", "-c", "user.email=t@example.invalid"])
            .args(args)
            .output()
            .unwrap();
        assert!(output.status.success(), "{args:?} {output:?}");
        String::from_utf8(output.stdout).unwrap().trim().to_owned()
    }

    /// Listing the branches, and choosing one that is gone, leave the device's
    /// remotes and refs alone; only a branch that exists changes them.
    #[tokio::test]
    async fn the_remotes_change_only_for_a_chosen_branch() {
        // As in git_status: the launcher is another crate's program.
        let launcher = std::env::current_exe()
            .unwrap()
            .parent()
            .and_then(Path::parent)
            .unwrap()
            .join("openpilot-process-child");
        if !launcher.is_file() {
            return;
        }
        let root = tempfile::tempdir().unwrap();
        let at = |name: &str| root.path().join(name);
        for name in ["official", "own"] {
            std::fs::create_dir(at(name)).unwrap();
            git(&at(name), &["init", "-q", "-b", "main"]);
            git(&at(name), &["commit", "-q", "--allow-empty", "-m", name]);
        }
        git(&at("official"), &["branch", "wip"]);
        let device = at("device");
        let own = at("own");
        git(
            root.path(),
            &["clone", "-q", own.to_str().unwrap(), "device"],
        );
        git(&device, &["remote", "add", "fork", own.to_str().unwrap()]);
        git(&device, &["fetch", "-q", "fork"]);
        // The official address, answered by a repository of this test.
        let official = format!("url.{}.insteadOf", at("official").display());
        git(&device, &["config", &official, ORIGIN]);
        let installer = device.join("rust/bin/openpilot-runtime-install");
        std::fs::create_dir_all(installer.parent().unwrap()).unwrap();
        std::fs::write(&installer, "#!/bin/sh\necho \"$@\" > installed\n").unwrap();
        std::fs::set_permissions(&installer, std::fs::Permissions::from_mode(0o755)).unwrap();
        let service = Service::new(Config {
            paths: Paths {
                repository: device.clone(),
                lock: at("lock"),
                launcher,
                videos: at("videos"),
                logs: at("logs"),
                carrot: at("carrot"),
                calibration: [at("cal1"), at("cal2")],
                tmux_log: at("tmux"),
                backup: at("backup"),
                history: at("history.json"),
            },
            params: None,
            git_status: None,
            auto_update: None,
        });
        let state = || {
            (
                std::fs::read_to_string(device.join(".git/config")).unwrap(),
                git(&device, &["show-ref"]),
            )
        };
        let before = state();
        let run = |action: &str, branch: &str| {
            service.sync(Value::object([
                ("action", Value::text(action)),
                ("branch", Value::text(branch)),
            ]))
        };

        let listed = run("git_reset_repo_fetch", "").await.unwrap().value;
        assert_eq!(
            listed.get("branches").encode().unwrap(),
            r#"["main", "wip"]"#
        );
        assert_eq!(state(), before);

        let gone = run("git_reset_repo_checkout", "gone").await.unwrap().value;
        assert!(!gone.get("ok").truth());
        assert_eq!(state(), before);

        let reset = run("git_reset_repo_checkout", "wip").await.unwrap().value;
        assert!(reset.get("ok").truth(), "{}", reset.encode().unwrap());
        assert_eq!(git(&device, &["remote"]), "origin");
        assert_eq!(git(&device, &["config", "remote.origin.url"]), ORIGIN);
        assert_eq!(
            git(&device, &["rev-parse", "origin/wip"]),
            git(&at("official"), &["rev-parse", "wip"])
        );
        let installed = std::fs::read_to_string(device.join("installed")).unwrap();
        assert!(installed.contains("--target origin/wip --branch wip"));
    }
}
