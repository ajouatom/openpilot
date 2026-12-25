use crate::{
    agnos::Agnos,
    params::Params,
    paths::Paths,
    process::{args, Commands},
    report, Error,
};
use chrono::{DateTime, Utc};
use indexmap::IndexMap;
use openpilot_hardware_info::HardwareInfo;
use openpilot_logging::producer::Logger;
use openpilot_timed::clock::Clock;
use std::path::Path;

pub struct Context<'a> {
    pub paths: &'a Paths,
    pub commands: &'a mut dyn Commands,
    pub hardware: &'a dyn HardwareInfo,
    pub agnos: &'a mut dyn Agnos,
    pub clock: &'a dyn Clock,
    pub logger: &'a mut Logger,
    pub is_agnos: bool,
}
impl Context<'_> {
    pub fn now(&self) -> Result<DateTime<Utc>, Error> {
        let nanos = self.clock.wall_nanos()?;
        DateTime::from_timestamp(
            i64::try_from(nanos / 1_000_000_000)
                .map_err(|_| Error::Contract("wall clock range"))?,
            ((nanos % 1_000_000_000) / 1000 * 1000) as u32,
        )
        .ok_or(Error::Contract("wall clock range"))
    }
}
pub struct Updater<'a> {
    pub params: Params,
    pub context: Context<'a>,
    pub branches: IndexMap<String, Option<String>>,
    pub has_internet: bool,
    default_none: bool,
}
impl<'a> Updater<'a> {
    pub fn new(params: Params, context: Context<'a>) -> Self {
        Self {
            params,
            context,
            branches: IndexMap::new(),
            has_internet: false,
            default_none: false,
        }
    }
    pub fn target_branch(&mut self) -> Result<String, Error> {
        let branch = match self
            .params
            .text("UpdaterTargetBranch", self.context.logger)?
        {
            Some(branch) => branch,
            None => self.get_branch(&self.context.paths.base.clone())?,
        };
        Ok(
            if self.context.hardware.get_device_type()? == "tizi" && branch == "release3" {
                "release-tizi".into()
            } else {
                branch
            },
        )
    }
    fn branch_hash(&mut self, branch: &str) -> Option<String> {
        self.branches
            .entry(branch.into())
            .or_insert_with(|| {
                if self.default_none {
                    None
                } else {
                    Some(String::new())
                }
            })
            .clone()
    }
    pub fn get_branch(&mut self, path: &Path) -> Result<String, Error> {
        Ok(self
            .context
            .commands
            .run(
                &args(&["git", "rev-parse", "--abbrev-ref", "HEAD"]),
                Some(path),
            )?
            .trim_end()
            .into())
    }
    pub fn get_commit_hash(&mut self, path: &Path) -> Result<String, Error> {
        Ok(self
            .context
            .commands
            .run(&args(&["git", "rev-parse", "HEAD"]), Some(path))?
            .trim_end()
            .into())
    }
    pub fn update_ready(&mut self) -> Result<bool, Error> {
        let finalized = self.context.paths.finalized();
        if !crate::common::get_consistent_flag(&finalized) {
            return Ok(false);
        }
        if finalized.join(".runtime-update-ready.json").try_exists()? {
            return Ok(true);
        }
        let base = self.context.paths.base.clone();
        let current_hash = self.get_commit_hash(&base)?;
        let target = self.target_branch()?;
        let hash_mismatch = Some(current_hash) != self.branch_hash(&target);
        let current_branch = self.get_branch(&base)?;
        let target = self.target_branch()?;
        let branch_mismatch = current_branch != target;
        let staged_branch = self.get_branch(&finalized)?;
        let target = self.target_branch()?;
        Ok((hash_mismatch || branch_mismatch) && staged_branch == target)
    }
    pub fn update_available(&mut self) -> Result<bool, Error> {
        let merged = self.context.paths.merged();
        if !merged.is_dir() || self.branches.is_empty() {
            return Ok(false);
        }
        let current_hash = self.get_commit_hash(&merged)?;
        let target = self.target_branch()?;
        let hash_mismatch = Some(current_hash) != self.branch_hash(&target);
        let current_branch = self.get_branch(&merged)?;
        let target = self.target_branch()?;
        Ok(hash_mismatch || current_branch != target)
    }
    pub fn setup_git_options(&mut self, path: &Path) -> Result<(), Error> {
        for (key, value) in [
            ("core.trustctime", "false"),
            ("core.checkStat", "minimal"),
            ("protocol.version", "2"),
            ("gc.auto", "0"),
            ("gc.autoDetach", "false"),
        ] {
            self.context
                .commands
                .run(&args(&["git", "config", key, value]), Some(path))?;
        }
        Ok(())
    }
    pub fn check_for_update(&mut self) -> Result<(), Error> {
        report::info(self.context.logger, "checking for updates")?;
        let merged = self.context.paths.merged();
        match self.context.commands.run(
            &args(&["git", "ls-remote", "origin", "HEAD"]),
            Some(&merged),
        ) {
            Ok(_) => self.has_internet = true,
            Err(Error::Command { .. }) => self.has_internet = false,
            Err(error) => return Err(error),
        }
        self.setup_git_options(&merged)?;
        let output = self
            .context
            .commands
            .run(&args(&["git", "ls-remote", "--heads"]), Some(&merged))?;
        self.branches.clear();
        self.default_none = true;
        for line in output.split('\n') {
            if let Some((hash, branch)) = remote_head(line) {
                self.branches.insert(branch.into(), Some(hash.into()));
            }
        }
        let current_branch = self.get_branch(&merged)?;
        let current_hash = self.get_commit_hash(&merged)?;
        let target = self.target_branch()?;
        let hash = self.branch_hash(&target);
        if current_branch != target || Some(&current_hash) != hash.as_ref() {
            report::info(
                self.context.logger,
                &format!(
                    "update available, {current_branch} ({}) -> {target} ({})",
                    short(&current_hash),
                    short(hash.as_deref().unwrap_or("None"))
                ),
            )?;
        } else {
            report::info(
                self.context.logger,
                &format!("up to date on {current_branch} ({})", short(&current_hash)),
            )?;
        }
        Ok(())
    }
    pub fn fetch_update(&mut self) -> Result<(), Error> {
        report::info(
            self.context.logger,
            "attempting git fetch inside staging overlay",
        )?;
        self.params.put("UpdaterState", b"downloading...")?;
        if !self
            .context
            .paths
            .finalized()
            .join(".runtime-update-ready.json")
            .try_exists()?
        {
            crate::common::set_consistent_flag(
                self.context.paths,
                &self.context.paths.finalized(),
                false,
            )?;
            self.params.put_bool("UpdateAvailable", false)?;
        }
        let merged = self.context.paths.merged();
        self.setup_git_options(&merged)?;
        self.context.commands.run(
            &args(&[
                "git",
                "config",
                "--replace-all",
                "remote.origin.fetch",
                "+refs/heads/*:refs/remotes/origin/*",
            ]),
            Some(&merged),
        )?;
        let branch = self.target_branch()?;
        let tip = self.branch_hash(&branch);
        let fetch = fetch_command(self.context.commands, &merged, &branch, tip)?;
        let output = self.context.commands.run(&fetch, Some(&merged))?;
        report::info(self.context.logger, &format!("git fetch success: {output}"))?;
        report::info(self.context.logger, "git reset in progress")?;
        let commands = [
            // AGNOS 20.8 has no git-lfs: the hook it left would fail this step.
            args(&[
                "git",
                "-c",
                "core.hooksPath=/dev/null",
                "checkout",
                "--force",
                "--no-recurse-submodules",
                "-B",
                &branch,
                "FETCH_HEAD",
            ]),
            args(&[
                "git",
                "branch",
                "--set-upstream-to",
                &format!("origin/{branch}"),
            ]),
            args(&["git", "reset", "--hard"]),
            args(&["git", "clean", "-xdff"]),
            args(&["git", "submodule", "sync"]),
            args(&["git", "submodule", "update", "--init", "--recursive"]),
            args(&[
                "git",
                "submodule",
                "foreach",
                "--recursive",
                "git",
                "reset",
                "--hard",
            ]),
        ];
        let mut outputs = Vec::new();
        for command in commands {
            outputs.push(self.context.commands.run(&command, Some(&merged))?);
        }
        report::info(
            self.context.logger,
            &format!("git reset success: {}", outputs.join("\n")),
        )?;
        if self.context.is_agnos {
            self.handle_agnos_update()?;
        }
        self.params.put("UpdaterState", b"finalizing update...")?;
        self.finalize_update()?;
        report::info(self.context.logger, "finalize success!")?;
        Ok(())
    }
}
/// The exit code of a fetch stopped at its time limit (coreutils `timeout`).
pub const FETCH_TIMED_OUT: i32 = 124;

/// carrot-server's shallow-clone rule (git_config/shallow.rs): on a shallow
/// clone a tip not here yet (`tip`, from ls-remote) is fetched at --depth=1,
/// since without depth a tip that merged another line brings that line's
/// whole history (GBs on 12-15); a tip already here is fetched without depth,
/// which would cut its history. 180 s, the server's limit for one branch,
/// bounds a stalled or oversized download.
pub fn fetch_command(
    commands: &mut dyn Commands,
    merged: &Path,
    branch: &str,
    tip: Option<String>,
) -> Result<Vec<String>, Error> {
    let shallow = commands
        .run(
            &args(&["git", "rev-parse", "--is-shallow-repository"]),
            Some(merged),
        )?
        .trim()
        == "true";
    let tip_here = match tip.filter(|tip| shallow && !tip.is_empty()) {
        Some(tip) => match commands.run(&args(&["git", "cat-file", "-e", &tip]), Some(merged)) {
            Ok(_) => true,
            Err(Error::Command { .. }) => false,
            Err(error) => return Err(error),
        },
        None => false,
    };
    let mut command = args(&["timeout", "180", "git", "fetch"]);
    if shallow && !tip_here {
        command.extend(args(&["--no-tags", "--depth=1"]));
    }
    command.extend(args(&["origin", branch]));
    Ok(command)
}
fn short(value: &str) -> String {
    value.chars().take(7).collect()
}
pub fn remote_head(line: &str) -> Option<(&str, &str)> {
    let line = line.trim_matches(|c: char| c.is_whitespace() || matches!(c, '\x1c'..='\x1f'));
    let (hash, rest) =
        line.split_once(|c: char| c.is_whitespace() || matches!(c, '\x1c'..='\x1f'))?;
    if !(5..=40).contains(&hash.len())
        || !hash
            .bytes()
            .all(|c| c.is_ascii_digit() || (b'a'..=b'f').contains(&c))
    {
        return None;
    }
    let branch = rest
        .trim_start_matches(|c: char| c.is_whitespace() || matches!(c, '\x1c'..='\x1f'))
        .strip_prefix("refs/heads/")?;
    if matches!(branch, "release2" | "release2-staging") {
        return None;
    }
    Some((hash, branch))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A staging overlay that tells whether it is shallow and has the tip.
    struct Overlay {
        shallow: bool,
        tip_here: bool,
    }
    impl Commands for Overlay {
        fn run(&mut self, argv: &[String], _: Option<&Path>) -> Result<String, Error> {
            match argv[1].as_str() {
                "rev-parse" => Ok(format!("{}\n", self.shallow)),
                "cat-file" if self.tip_here => Ok(String::new()),
                _ => Err(Error::Command {
                    command: argv.to_vec(),
                    code: 1,
                    output: String::new(),
                }),
            }
        }
    }

    #[test]
    fn a_shallow_clone_fetches_a_new_tip_at_depth_one_within_the_limit() {
        let fetch = |shallow, tip_here, tip: &str| {
            let mut overlay = Overlay { shallow, tip_here };
            fetch_command(&mut overlay, Path::new(""), "carrot-wip", Some(tip.into()))
                .unwrap()
                .join(" ")
        };
        let new_tip = "timeout 180 git fetch --no-tags --depth=1 origin carrot-wip";
        assert_eq!(fetch(true, false, "abc1234"), new_tip);
        // ls-remote did not list the tip, so there is none to look for.
        assert_eq!(fetch(true, true, ""), new_tip);
        // A tip already here keeps its history; a full clone keeps the fetch.
        let whole = "timeout 180 git fetch origin carrot-wip";
        assert_eq!(fetch(true, true, "abc1234"), whole);
        assert_eq!(fetch(false, false, "abc1234"), whole);
    }
}
