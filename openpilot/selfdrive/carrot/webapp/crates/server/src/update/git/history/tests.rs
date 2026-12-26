use super::*;
use std::{
    fs,
    io::Write,
    path::PathBuf,
    process::{Command, Stdio},
};

struct Repo(PathBuf);

impl Drop for Repo {
    fn drop(&mut self) {
        fs::remove_dir_all(&self.0).unwrap();
    }
}

impl Repo {
    fn git(&self) -> Command {
        let mut git = Command::new("/usr/bin/git");
        git.current_dir(&self.0)
            .env_clear()
            .env("PATH", "/usr/bin:/bin")
            .env("GIT_CONFIG_NOSYSTEM", "1")
            .env("GIT_CONFIG_GLOBAL", "/dev/null");
        git
    }

    fn new() -> Self {
        let path = std::env::temp_dir().join(format!("cw-history-{}", getrandom::u64().unwrap()));
        fs::create_dir(&path).unwrap();
        let repo = Self(path);
        let status = repo
            .git()
            .args(["init", "-q", "-b", "main"])
            .status()
            .unwrap();
        assert!(status.success());

        // Build a >512 KiB log. The root has a later timestamp than its
        // descendants and a different calendar date in the recorded zone.
        let mut import = repo
            .git()
            .args(["fast-import", "--quiet"])
            .stdin(Stdio::piped())
            .spawn()
            .unwrap();
        let mut input = import.stdin.take().unwrap();
        for i in 0..362 {
            let zone = if i == 0 { "+0900" } else { "-0800" };
            let time = if i == 0 { 1709218860 } else { 1709215260 };
            let tag = if i % 3 == 0 { "수정 Patch" } else { "Other" };
            let title = format!("{i} {tag} {}", "x".repeat(1600));
            writeln!(
                input,
                "commit refs/heads/main\ncommitter Test <test@example.invalid> {time} {zone}\ndata {}\n{title}\n",
                title.len()
            )
            .unwrap();
        }
        drop(input);
        assert!(import.wait().unwrap().success());
        repo
    }

    fn revision(&self, name: &str) -> String {
        let out = self.git().args(["rev-parse", name]).output().unwrap();
        assert!(out.status.success());
        String::from_utf8(out.stdout).unwrap().trim().to_owned()
    }
}

#[test]
fn oldest_search_result_restores_even_when_the_commit_clock_went_backwards() {
    use carrot_protocol::update::{GitAction, GitChange, GitOutcome};
    let repo = Repo::new();
    let target = repo.revision("HEAD~361");
    let change = GitChange {
        action: GitAction::Restore,
        head: repo.revision("HEAD"),
        branch: Some("main".into()),
        target: target.clone(),
        name: None,
        key: String::new(),
        keep: false,
    };
    let repository = super::super::repository_id(&repo.0).unwrap();
    let result = super::super::apply(
        &repo.0,
        &repo.0.join("test.lock"),
        super::super::Change {
            request: &change,
            repository,
            behind: None,
            automatic: None,
        },
    );
    assert_eq!(result.outcome, GitOutcome::Applied);
    assert_eq!(repo.revision("HEAD"), target);
    assert_eq!(repo.revision("main"), change.head);
}

#[test]
fn paged_search_continues_at_the_next_raw_match_and_reaches_the_oldest_day() {
    let repo = Repo::new();
    let mut request = HistoryRequest {
        head: repo.revision("HEAD"),
        offset: 0,
        cursor: None,
        query: "PATCH   수정".into(),
        date: String::new(),
    };
    for (count, first, last, next) in [
        (50, 360, 213, Some(151)),
        (50, 210, 63, Some(301)),
        (21, 60, 0, None),
    ] {
        let page = history(&repo.0, &request).unwrap();
        assert_eq!(page.commits.len(), count);
        assert!(page.commits[0].message.starts_with(&format!("{first} ")));
        assert!(
            page.commits[count - 1]
                .message
                .starts_with(&format!("{last} "))
        );
        assert_eq!(page.next_offset, next);
        assert_eq!(page.next_cursor.is_some(), next.is_some());
        request.cursor = page.next_cursor;
        request.offset = next.unwrap_or_default();
    }
    let oldest = repo.revision("HEAD~361");
    request.query = format!("2024/03/01 patch {}", oldest[..10].to_uppercase());
    request.date = "2024-03-01".into();
    let page = history(&repo.0, &request).unwrap();
    assert!(!page.shallow);
    assert_eq!(page.commits.len(), 1);
    assert_eq!(page.commits[0].hash, oldest);
    assert_eq!(page.commits[0].message.chars().count(), 500);
    assert_eq!(page.commits[0].committed_at, "2024-03-01T00:01:00+09:00");
    request.date = "2024-02-29".into();
    let empty = history(&repo.0, &request).unwrap();
    assert!(empty.commits.is_empty() && empty.next_offset.is_none());

    fs::write(repo.0.join(".git/shallow"), format!("{}\n", request.head)).unwrap();
    request.date.clear();
    request.query.clear();
    let page = history(&repo.0, &request).unwrap();
    assert!(page.shallow && page.next_offset.is_none());
    assert_eq!(page.commits.len(), 1);
    request.head = oldest;
    assert!(matches!(
        history(&repo.0, &request),
        Err(ErrorCode::Conflict)
    ));
}

#[test]
fn continuation_is_bound_to_the_filter_checkout_and_actual_shallow_boundary() {
    let repo = Repo::new();
    let mut request = HistoryRequest {
        head: repo.revision("HEAD"),
        offset: 0,
        query: "수정".into(),
        date: String::new(),
        cursor: None,
    };
    let boundary = repo.0.join(".git/shallow");
    let deeper = repo.revision("HEAD~300");
    fs::write(&boundary, format!("{}\n", repo.revision("HEAD~240"))).unwrap();
    let first = history(&repo.0, &request).unwrap();
    assert!(first.shallow);
    request.offset = first.next_offset.unwrap();
    request.cursor = first.next_cursor;
    let stale = |request: &HistoryRequest| {
        assert!(matches!(
            history(&repo.0, request),
            Err(ErrorCode::Conflict)
        ))
    };
    request.offset += 1;
    stale(&request);
    request.offset -= 1;
    request.date = "2024-02-29".into();
    stale(&request);
    request.date.clear();
    request.query = "Patch".into();
    stale(&request);
    request.query = "수정".into();
    let git = |args: &[&str]| assert!(repo.git().args(args).status().unwrap().success());
    git(&["remote", "add", "source", "../different"]);
    stale(&request);
    git(&["remote", "remove", "source"]);
    git(&["switch", "-qc", "also-here"]);
    stale(&request);
    git(&["switch", "-q", "main"]);
    assert!(history(&repo.0, &request).is_ok());
    fs::write(&boundary, format!("{deeper}\n")).unwrap();
    stale(&request);
    // A pre-cursor client can still page by raw offset and HEAD alone.
    request.cursor = None;
    assert!(history(&repo.0, &request).unwrap().shallow);
}

#[test]
fn paged_walk_visits_both_sides_of_a_merge_once_with_identical_timestamps() {
    let repo = Repo::new();
    let commit = |parents: &[&str], title: &str| {
        let out = repo
            .git()
            .env("GIT_COMMITTER_DATE", "1709215260 -0800")
            .args([
                "-c",
                "user.name=Test",
                "-c",
                "user.email=test@example.invalid",
                "commit-tree",
                "HEAD^{tree}",
                "-m",
                title,
            ])
            .args(parents)
            .output()
            .unwrap();
        assert!(out.status.success());
        String::from_utf8(out.stdout).unwrap().trim().to_owned()
    };
    let side = commit(&["-p", "HEAD~80"], "side");
    let head = commit(&["-p", "HEAD", "-p", &side], "merge");
    assert!(
        repo.git()
            .args(["update-ref", "HEAD", &head])
            .status()
            .unwrap()
            .success()
    );
    let mut request = HistoryRequest {
        head,
        offset: 0,
        cursor: None,
        query: String::new(),
        date: String::new(),
    };
    let mut seen = std::collections::HashSet::new();
    loop {
        let page = history(&repo.0, &request).unwrap();
        for commit in page.commits {
            assert!(seen.insert(commit.hash));
        }
        let Some(next) = page.next_offset else { break };
        request.offset = next;
        request.cursor = page.next_cursor;
    }
    assert!(seen.contains(&side));
    assert_eq!(seen.len(), 364);
}

#[test]
fn rejects_invalid_filters_before_starting_git() {
    let mut request = HistoryRequest {
        head: "a".repeat(40),
        offset: 0,
        cursor: None,
        query: String::new(),
        date: String::new(),
    };
    let invalid = |req: &HistoryRequest| {
        assert!(matches!(
            history(Path::new(""), req),
            Err(ErrorCode::InvalidRequest)
        ))
    };
    for day in [
        "2023-02-29",
        "2024-04-31",
        "0000-01-01",
        "2024-1-2",
        "2024-+1-02",
    ] {
        request.date = day.into();
        invalid(&request);
    }
    request.date.clear();
    request.query = "한".repeat(129);
    invalid(&request);
    request.query.clear();
    request.offset = u32::MAX;
    invalid(&request);
    request.offset = 0;
    request.head = "--all".into();
    invalid(&request);
}
