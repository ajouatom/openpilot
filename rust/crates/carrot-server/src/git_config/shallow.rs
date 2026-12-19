//! Shared by Carrot Web and native 6999 recovery. The caller holds the repo lock.
use super::{
    commands::{git, run, Deadline, Options},
    Failure, Repository,
};

pub(super) fn is_shallow(repository: &Repository<'_>) -> Result<bool, Failure> {
    Ok(git(
        repository,
        &["rev-parse", "--is-shallow-repository"],
        Options::default(),
    )? == "true")
}

pub(super) fn is_ancestor(
    repository: &Repository<'_>,
    before: &str,
    target: &str,
) -> Result<bool, Failure> {
    let args = [
        "--no-replace-objects",
        "merge-base",
        "--is-ancestor",
        before,
        target,
    ];
    let result = run(repository, &args, Deadline::Integer(15))?;
    match result.code {
        0 => Ok(true),
        1 => Ok(false),
        _ => Err(Failure::Caught(result.stderr)),
    }
}

pub(super) fn excluded(specs: &[String], source: &str) -> bool {
    specs.iter().any(|spec| {
        spec.strip_prefix('^').is_some_and(|pattern| {
            if let Some((prefix, suffix)) = pattern.split_once('*') {
                source.starts_with(prefix) && source.ends_with(suffix)
            } else {
                pattern == source
            }
        })
    })
}

fn fetch(
    repository: &Repository<'_>,
    remote: &str,
    source: &str,
    expected: &str,
    depth: Option<&str>,
) -> Result<(), Failure> {
    let mut args = vec![
        "fetch",
        "--no-tags",
        "--no-prune",
        "--no-prune-tags",
        "--no-recurse-submodules",
        "--refmap=",
    ];
    args.extend(depth);
    args.extend(["--", remote, source]);
    git(
        repository,
        &args,
        Options {
            deadline: Deadline::Integer(if depth.is_some() { 45 } else { 180 }),
            ..Options::default()
        },
    )?;
    let fetched = git(
        repository,
        &["rev-parse", "--verify", "FETCH_HEAD^{commit}"],
        Options::default(),
    )?;
    if fetched != expected {
        return Err(Failure::Caught(format!(
            "Remote branch {remote}/{source} changed during fetch; retry."
        )));
    }
    Ok(())
}

pub(super) fn fetch_branch(
    repository: &Repository<'_>,
    remote: &str,
    branch: &str,
    expected: &str,
    before: Option<&str>,
) -> Result<(), Failure> {
    let source = format!("refs/heads/{branch}");
    let target = format!("refs/remotes/{remote}/{branch}");
    let object = format!("{expected}^{{commit}}");
    if run(
        repository,
        &["cat-file", "-e", &object],
        Deadline::Integer(15),
    )?
    .code
        != 0
    {
        let depth = is_shallow(repository)?.then_some("--depth=1");
        fetch(repository, remote, &source, expected, depth)?;
    }
    if let Some(before) = before {
        for increment in [1, 3, 12, 48] {
            if is_ancestor(repository, before, expected)? {
                break;
            }
            if is_ancestor(repository, expected, before)? || !is_shallow(repository)? {
                break;
            }
            // Count the first-parent history already present so a retry cannot
            // keep downloading history after reaching the same limit.
            let depth = git(
                repository,
                &[
                    "rev-list",
                    "--first-parent",
                    "--count",
                    "--max-count=65",
                    expected,
                ],
                Options::default(),
            )?
            .parse::<u32>()
            .map_err(|_| Failure::Caught("Unable to measure shallow history.".into()))?;
            let deepen = increment.min(65u32.saturating_sub(depth));
            if deepen == 0 {
                break;
            }
            let depth = format!("--deepen={deepen}");
            fetch(repository, remote, &source, expected, Some(&depth))?;
        }
        if !is_ancestor(repository, before, expected)? {
            return Err(Failure::Caught(format!(
                "Cannot fast-forward to {remote}/{branch}: local HEAD is ahead, has diverged, or is beyond the shallow history limit. Local HEAD was preserved."
            )));
        }
    }
    // Publish the advertised tip only after the fetch and any ancestry check.
    git(
        repository,
        &["update-ref", "--no-deref", &target, expected],
        Options::default(),
    )?;
    Ok(())
}
