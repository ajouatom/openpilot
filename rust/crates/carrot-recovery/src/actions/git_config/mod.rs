//! Source: openpilot/selfdrive/carrot/server/services/git_config.py and the native #225 repair helper.
mod commands;
#[path = "../../../../carrot-server/src/git_config/repair.rs"]
mod repair;
#[path = "../../../../carrot-server/src/git_config/shallow.rs"]
mod shallow;
pub(super) mod text;
mod upstream;

use crate::Error;
use std::{os::fd::BorrowedFd, path::Path};

fn source_error(error: Failure) -> Error {
    match error {
        Failure::Caught(message) => Error::Source(message),
        Failure::Boundary(error) => error,
    }
}

pub(super) fn is_shallow(repository: &Repository<'_>) -> Result<bool, Error> {
    shallow::is_shallow(repository).map_err(source_error)
}

pub(super) fn fetch_for_checkout(
    repository: &Repository<'_>,
    remote: &str,
    branch: &str,
) -> Result<String, Error> {
    use commands::{git, Deadline, Options};
    let source = format!("refs/heads/{branch}");
    let target = format!("refs/remotes/{remote}/{branch}");
    let specs = text::lines(
        &git(
            repository,
            &["config", "--get-all", &format!("remote.{remote}.fetch")],
            Options {
                allowed: &[0, 1],
                ..Options::default()
            },
        )
        .map_err(source_error)?,
    );
    if shallow::excluded(&specs, &source) {
        return Err(Error::Source(format!(
            "Branch {source} is excluded by the fetch configuration."
        )));
    }
    let listing = git(
        repository,
        &["ls-remote", "--exit-code", "--heads", "--", remote, &source],
        Options {
            deadline: Deadline::Integer(45),
            ..Options::default()
        },
    )
    .map_err(source_error)?;
    let expected = listing
        .lines()
        .filter_map(|line| line.split_once('\t'))
        .find(|(_, reference)| *reference == source)
        .map(|(commit, _)| commit)
        .ok_or_else(|| Error::Source(format!("Remote branch {remote}/{branch} is unavailable.")))?;
    let local = git(
        repository,
        &["rev-parse", "--quiet", "--verify", &source],
        Options {
            allowed: &[0, 1],
            ..Options::default()
        },
    )
    .map_err(source_error)?;
    if !local.is_empty() {
        if local == expected {
            return Ok(source);
        }
        return Err(Error::Source(format!(
            "Local branch {branch} has a different commit; switch to it and pull separately."
        )));
    }
    shallow::fetch_branch(repository, remote, branch, expected, None).map_err(source_error)?;
    // Depth-one/single-branch clones may have no mapping for the selected
    // branch. Add only that mapping so creating its local upstream works.
    let exact = format!("{source}:{target}");
    let wildcard = format!("refs/heads/*:refs/remotes/{remote}/*");
    if !specs.iter().any(|spec| {
        let spec = spec.trim_start_matches('+');
        spec == exact || spec == wildcard
    }) {
        git(
            repository,
            &[
                "config",
                "--local",
                "--add",
                &format!("remote.{remote}.fetch"),
                &format!("+{exact}"),
            ],
            Options::default(),
        )
        .map_err(source_error)?;
    }
    Ok(target)
}

/// The caller holds the transaction lock around this multi-command operation.
pub struct Repository<'a> {
    pub directory: &'a Path,
    pub launcher: &'a Path,
    pub lock: Option<BorrowedFd<'a>>,
}

enum Failure {
    Caught(String),
    Boundary(Error),
}

pub fn repair_git_config(
    repository: &Repository<'_>,
    remote: Option<&str>,
    repair_upstream: bool,
) -> Result<(i32, String), Error> {
    let options = repair::RepairOptions {
        remote,
        upstream: repair_upstream,
        pull: false,
    };
    repair(repository, options)
}

fn repair(
    repository: &Repository<'_>,
    options: repair::RepairOptions<'_>,
) -> Result<(i32, String), Error> {
    let mut messages = Vec::new();
    match repair::run(repository, options, &mut messages) {
        Ok(Some(message)) => Ok((0, message)),
        Ok(None) => Ok((0, messages.join("\n"))),
        Err(Failure::Caught(message)) => {
            messages.push(format!("Git configuration repair failed: {message}"));
            Ok((1, messages.join("\n")))
        }
        Err(Failure::Boundary(error)) => Err(error),
    }
}

pub fn prepare_git_pull(repository: &Repository<'_>) -> Result<(i32, String, String), Error> {
    let (code, output) = repair(
        repository,
        repair::RepairOptions {
            remote: None,
            upstream: true,
            pull: true,
        },
    )?;
    if code != 0 {
        return Ok((code, output, String::new()));
    }
    match commands::run(
        repository,
        &["rev-parse", "--verify", "@{upstream}^{commit}"],
        commands::Deadline::Integer(15),
    ) {
        Ok(result) if result.code != 0 => Ok((
            result.code,
            format!("{output}\n{}", result.stderr),
            String::new(),
        )),
        Ok(result) => match shallow::is_ancestor(repository, "HEAD", &result.stdout) {
            Ok(true) => Ok((0, output, result.stdout)),
            Ok(false) => Ok((
                1,
                format!("{output}\nCannot fast-forward to the upstream commit."),
                String::new(),
            )),
            Err(Failure::Caught(message)) => Ok((1, format!("{output}\n{message}"), String::new())),
            Err(Failure::Boundary(error)) => Err(error),
        },
        Err(Failure::Caught(message)) => Ok((1, format!("{output}\n{message}"), String::new())),
        Err(Failure::Boundary(error)) => Err(error),
    }
}
