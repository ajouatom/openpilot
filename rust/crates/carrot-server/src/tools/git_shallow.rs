//! Fetches of the needed branches only, for the Git tools:
//! joongyu01/carrot-wip-dev tools/dispatcher.py `_stream_git_steps` /
//! `_run_git_steps` over git_config's fetch_all_commands,
//! fetch_branch_commands and server_refs.
use super::{
    context::Context,
    runner::{Completed, Failure},
};
use crate::{git_config, Error};
use std::{os::fd::AsFd, sync::Arc};

impl Context {
    /// Runs a git_config query off the event loop, under this job's lock.
    async fn planned<T: Send + 'static>(
        &self,
        plan: impl FnOnce(&git_config::Repository<'_>) -> T + Send + 'static,
    ) -> Result<T, Failure> {
        let config = Arc::clone(&self.config);
        let lock = self.runner.lock.clone();
        let planned = tokio::task::spawn_blocking(move || {
            plan(&git_config::Repository {
                directory: &config.paths.repository,
                launcher: &config.paths.launcher,
                lock: lock.as_ref().map(|file| file.as_fd()),
            })
        })
        .await
        .map_err(|error| Error::Source(error.to_string()))?;
        Ok(planned)
    }

    /// Runs the planned commands one at a time and stops at the first failure.
    /// A plan that could not be made (Git cannot be queried) is exit code 1
    /// with the reason as output.
    async fn steps(
        &self,
        planned: Result<Vec<Vec<String>>, String>,
        timeout: u64,
    ) -> Result<Completed, Failure> {
        let steps = match planned {
            Ok(steps) => steps,
            Err(message) => {
                self.append(&format!("{message}\n"))?;
                return Ok(Completed {
                    streams: None,
                    code: 1,
                    output: message,
                });
            }
        };
        let mut code = 0;
        let mut outputs = Vec::new();
        for argv in steps {
            let step = self.command(&argv, timeout, true).await?;
            code = step.code;
            if !step.output.is_empty() {
                outputs.push(step.output);
            }
            if code != 0 {
                break;
            }
        }
        Ok(Completed {
            streams: None,
            code,
            output: outputs.join("\n"),
        })
    }

    /// `command`, a fetch of `--all` or of the named remotes: only the upstreams
    /// of the local branches are fetched, on a shallow clone a new tip at depth 1.
    pub async fn fetch_all(&self, command: &[&str], timeout: u64) -> Result<Completed, Failure> {
        let command: Vec<String> = command.iter().map(|part| (*part).to_owned()).collect();
        let planned = self
            .planned(move |repository| {
                let command: Vec<&str> = command.iter().map(String::as_str).collect();
                git_config::fetch_all_commands(repository, &command)
            })
            .await?;
        self.steps(planned, timeout).await
    }

    /// Fetches `<remote>/<name>`, which `fetch_all` no longer brings. `refresh`
    /// also when a local `<name>` exists (the caller stages the remote's tip).
    pub async fn fetch_branch(
        &self,
        remote: &str,
        name: &str,
        refresh: bool,
    ) -> Result<Completed, Failure> {
        let (remote, name) = (remote.to_owned(), name.to_owned());
        let planned = self
            .planned(move |repository| {
                git_config::fetch_branch_commands(repository, &remote, &name, refresh)
            })
            .await?;
        self.steps(planned, 900).await
    }

    /// The branches of the repository at `url`, which need not be a remote here.
    pub async fn branches_at(
        &self,
        url: &'static str,
    ) -> Result<Result<Vec<String>, String>, Failure> {
        self.planned(move |repository| git_config::branches_at(repository, url))
            .await
    }

    /// Every remote's branches as the server lists them ("origin/<name>" lines),
    /// since foreign branches are not fetched.
    pub async fn server_refs(&self) -> Result<Completed, Failure> {
        let (code, output) = self.planned(git_config::server_refs).await?;
        Ok(Completed {
            streams: None,
            code,
            output,
        })
    }
}
