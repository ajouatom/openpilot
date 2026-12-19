//! Source: openpilot/selfdrive/carrot/server/services/git_config.py (#225).
mod commands;
mod repair;
mod shallow;
mod text;
mod upstream;

use crate::Error;
use std::{os::fd::BorrowedFd, path::Path};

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
