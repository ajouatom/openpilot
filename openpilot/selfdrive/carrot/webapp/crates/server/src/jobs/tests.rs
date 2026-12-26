use super::*;
use tokio::sync::broadcast::error::TryRecvError;

fn submission(key: u64) -> Submission {
    Submission {
        request_id: 42,
        key,
        kind: JobKind::LogUpload,
        total: 3,
        cancelable: true,
    }
}

fn single(key: u64) -> Submission {
    Submission {
        total: 1,
        cancelable: false,
        ..submission(key)
    }
}

#[test]
fn private_receipt_and_terminal_counts_commit_together() {
    let store = JobStore::memory();
    assert!(!store.durable());
    let plain = store.submit(single(1)).unwrap().job;
    let batch = store.submit_bound(submission(2), [0; 32]).unwrap().job;
    for job in [plain, batch] {
        assert_eq!(
            store.finish_bound(&job.job_id, JobStatus::Succeeded, None),
            Err(JobError::InvalidTransition)
        );
    }
    for (key, status, counts) in [
        (3, JobStatus::Succeeded, (1, 0)),
        (4, JobStatus::Failed, (0, 1)),
        (5, JobStatus::Interrupted, (0, 0)),
    ] {
        let id = store
            .submit_bound(single(key), [0xab; 32])
            .unwrap()
            .job
            .job_id;
        assert_eq!(store.get(&id).unwrap().status, JobStatus::Queued);
        assert_eq!(store.start_bound(&id).unwrap().status, JobStatus::Running);
        assert_eq!(store.start_bound(&id), Err(JobError::InvalidTransition));
        let (_, mut live) = store.subscribe().unwrap();
        for value in ["\n".to_owned(), "x".repeat(65)] {
            assert_eq!(
                store.finish_bound(&id, status, Some(value)),
                Err(JobError::InvalidTransition)
            );
        }
        assert_eq!(store.receipt(&id), Ok(None));
        let result = store
            .finish_bound(&id, status, Some("private".into()))
            .unwrap();
        assert_eq!((result.succeeded, result.failed), counts);
        assert_eq!(result.status, status);
        assert_eq!(store.receipt(&id), Ok(Some("private".into())));
        let event = live.try_recv().unwrap();
        assert_eq!(event.payload.jobs[0], result);
        let payload = serde_json::to_string(&*event.payload).unwrap();
        assert!(!payload.contains("private") && !payload.contains(&"ab".repeat(32)));
        assert_eq!(
            store.finish_bound(&id, status, None),
            Err(JobError::InvalidTransition)
        );
        assert!(matches!(live.try_recv(), Err(TryRecvError::Empty)));
    }
}

#[test]
fn subscription_sees_each_commit_once_across_a_concurrent_join() {
    let store = JobStore::memory();
    let (initial, mut existing) = store.subscribe().unwrap();
    assert_eq!(initial.cursor, 0);
    assert!(initial.payload.jobs.is_empty());
    let first = store.submit(submission(1)).unwrap().job;
    let writer = store.clone();
    let pending = std::thread::spawn(move || writer.submit(submission(2)).unwrap().job);
    let (joined, mut live) = store.subscribe().unwrap();
    let second = pending.join().unwrap();

    let one = existing.try_recv().unwrap();
    let two = existing.try_recv().unwrap();
    assert_eq!((one.cursor, two.cursor), (1, 2));
    assert_eq!(one.payload.jobs, std::slice::from_ref(&first));
    assert_eq!(two.payload.jobs, [second, first]);
    if joined.cursor == 1 {
        assert_eq!(joined.payload, one.payload);
        let next = live.try_recv().unwrap();
        assert_eq!(next.cursor, 2);
        assert_eq!(next.payload, two.payload);
    } else {
        assert_eq!(joined.cursor, 2);
        assert_eq!(joined.payload, two.payload);
    }
    assert!(matches!(live.try_recv(), Err(TryRecvError::Empty)));
}

#[test]
fn retries_no_ops_and_errors_do_not_advance_the_cursor() {
    let store = JobStore::memory();
    let id = store.submit(submission(1)).unwrap().job.job_id;
    let (joined, mut live) = store.subscribe().unwrap();
    assert_eq!(joined.cursor, 1);
    assert!(!store.submit(submission(1)).unwrap().created);
    store.progress(&id, 0, 0).unwrap();
    assert_eq!(store.clear_finished(), Ok(0));
    assert_eq!(store.finish(&id, 0, 0), Err(JobError::InvalidTransition));
    assert!(matches!(live.try_recv(), Err(TryRecvError::Empty)));
    let result = store.finish(&id, 2, 1).unwrap();
    let finished = live.try_recv().unwrap();
    assert_eq!(finished.cursor, 2);
    assert_eq!(finished.payload.jobs, [result]);
    assert_eq!(store.clear_finished(), Ok(1));
    let cleared = live.try_recv().unwrap();
    assert_eq!(cleared.cursor, 3);
    assert!(cleared.payload.jobs.is_empty());
}

#[test]
fn lagged_listener_can_rejoin_at_the_current_snapshot() {
    let store = JobStore::memory();
    let total = UPDATE_CAPACITY as u32 + 1;
    let id = store
        .submit(Submission {
            total,
            ..submission(1)
        })
        .unwrap()
        .job
        .job_id;
    let (_, mut slow) = store.subscribe().unwrap();
    for count in 1..=total {
        store.progress(&id, count, 0).unwrap();
    }
    assert!(matches!(slow.try_recv(), Err(TryRecvError::Lagged(1))));
    let (fresh, mut live) = store.subscribe().unwrap();
    assert_eq!(fresh.cursor, u64::from(total) + 1);
    assert_eq!(*fresh.payload, store.snapshot().unwrap());
    let result = store.finish(&id, total, 0).unwrap();
    let next = live.try_recv().unwrap();
    assert_eq!(next.cursor, fresh.cursor + 1);
    assert_eq!(next.payload.jobs, [result]);
}

#[test]
fn simultaneous_retries_create_one_job_and_share_the_result() {
    let store = JobStore::memory();
    let handles: Vec<_> = (1..=4)
        .map(|request_id| {
            let store = store.clone();
            std::thread::spawn(move || {
                store
                    .submit(Submission {
                        request_id,
                        ..submission(5)
                    })
                    .unwrap()
            })
        })
        .collect();
    let replies: Vec<_> = handles.into_iter().map(|h| h.join().unwrap()).collect();
    assert_eq!(replies.iter().filter(|s| s.created).count(), 1);
    let first = &replies[0].job;
    assert!(replies.iter().all(|s| s.job == *first));
    let id = &first.job_id;
    assert_ne!(id, &first.request_id);
    assert_eq!(
        store.submit(Submission {
            kind: JobKind::Diagnostics,
            ..submission(5)
        }),
        Err(JobError::Conflict)
    );
    let progress = store.progress(id, 1, 1).unwrap();
    assert_eq!(store.snapshot().unwrap().jobs, [progress]);
    for (good, bad) in [(0, 1), (2, 2), (u32::MAX, 1)] {
        assert_eq!(
            store.progress(id, good, bad),
            Err(JobError::InvalidTransition)
        );
    }
    assert_eq!(store.finish(id, 1, 1), Err(JobError::InvalidTransition));
    let result = store.finish(id, 2, 1).unwrap();
    assert_eq!(result.status, JobStatus::PartialFailure);
    assert_eq!(store.get(id).unwrap(), result);
    assert_eq!(
        store.snapshot().unwrap().jobs,
        std::slice::from_ref(&result)
    );
    assert_eq!(
        store.submit(submission(5)).unwrap(),
        Submitted {
            job: result,
            created: false
        }
    );
    assert_eq!(store.finish(id, 3, 0), Err(JobError::InvalidTransition));
    assert_eq!(store.clear_finished(), Ok(1));
    assert_eq!(store.get(id), Err(JobError::NotFound));
    assert_eq!(store.submit(submission(5)), Err(JobError::Conflict));
}

#[test]
fn clearing_a_batch_retires_the_oldest_keys_first() {
    let store = JobStore::memory();
    for key in 0..=(MAX_RETIRED + MAX_FINISHED) as u64 {
        let job = store.submit(submission(key)).unwrap().job;
        store.finish(&job.job_id, 3, 0).unwrap();
        if key + 1 == MAX_FINISHED as u64 {
            assert_eq!(store.clear_finished(), Ok(MAX_FINISHED));
        }
    }
    assert_eq!(store.submit(submission(1)), Err(JobError::Conflict));
    assert_eq!(
        store.submit(submission(MAX_FINISHED as u64 - 1)),
        Err(JobError::Conflict)
    );
    assert!(store.submit(submission(0)).unwrap().created);
}

#[test]
fn cancellation_is_a_request_until_the_worker_answers() {
    let store = JobStore::memory();
    let id = store.submit(submission(1)).unwrap().job.job_id;
    assert_eq!(store.confirm_cancel(&id), Err(JobError::InvalidTransition));
    store.progress(&id, 1, 0).unwrap();
    let pending = store.request_cancel(&id).unwrap();
    assert_eq!(pending.status, JobStatus::CancelRequested);
    assert_eq!(store.request_cancel(&id).unwrap(), pending);
    assert_eq!(store.clear_finished(), Ok(0));
    let canceled = store.confirm_cancel(&id).unwrap();
    assert_eq!(
        (canceled.status, canceled.succeeded),
        (JobStatus::Canceled, 1)
    );
    assert_eq!(store.request_cancel(&id), Err(JobError::NotCancelable));

    let retry = store.submit(submission(2)).unwrap().job.job_id;
    store.request_cancel(&retry).unwrap();
    assert_eq!(
        store.refuse_cancel(&retry).unwrap().status,
        JobStatus::CancelRefused
    );
    assert_eq!(store.request_cancel(&retry), Err(JobError::NotCancelable));
    assert_eq!(store.clear_finished(), Ok(1));
    assert_eq!(
        store.finish(&retry, 3, 0).unwrap().status,
        JobStatus::Succeeded
    );

    let id = store
        .submit(Submission {
            cancelable: false,
            ..submission(3)
        })
        .unwrap()
        .job
        .job_id;
    assert_eq!(store.request_cancel(&id), Err(JobError::NotCancelable));
    let id = store.submit(submission(4)).unwrap().job.job_id;
    store.request_cancel(&id).unwrap();
    assert_eq!(store.finish(&id, 0, 3).unwrap().status, JobStatus::Failed);
    assert_eq!(store.confirm_cancel(&id), Err(JobError::InvalidTransition));
}

#[test]
fn retention_does_not_evict_active_work() {
    let store = JobStore::memory();
    let active = store.submit(submission(0)).unwrap().job;
    let last = (MAX_RETIRED + MAX_FINISHED + 1) as u64;
    for key in 1..=last {
        let job = store.submit(submission(key)).unwrap().job;
        store.finish(&job.job_id, 3, 0).unwrap();
    }
    let snapshot = store.snapshot().unwrap();
    assert_eq!(snapshot.jobs.len(), MAX_FINISHED + 1);
    assert_eq!(snapshot.jobs.last(), Some(&active));
    assert_eq!(store.lock().unwrap().history.retired.len(), MAX_RETIRED);
    assert_eq!(store.submit(submission(2)), Err(JobError::Conflict));
    for n in 1..MAX_ACTIVE {
        store.submit(submission(last + n as u64)).unwrap();
    }
    assert_eq!(store.submit(submission(1000)), Err(JobError::Capacity));
    assert_eq!(store.submit(submission(0)).unwrap().job, active);
    assert_eq!(store.clear_finished(), Ok(MAX_FINISHED));
    assert_eq!(store.snapshot().unwrap().jobs.len(), MAX_ACTIVE);
}

#[cfg(unix)]
mod disk {
    use super::*;
    use std::{
        fs,
        os::unix::fs::{PermissionsExt, symlink},
        path::PathBuf,
    };

    struct TempDir(PathBuf);

    impl TempDir {
        fn new() -> Self {
            let mut bytes = [0; 16];
            getrandom::fill(&mut bytes).unwrap();
            let path =
                std::env::temp_dir().join(format!("cw-jobs-{:032x}", u128::from_le_bytes(bytes)));
            fs::create_dir(&path).unwrap();
            Self(path)
        }
    }

    impl Drop for TempDir {
        fn drop(&mut self) {
            fs::remove_dir_all(&self.0).unwrap();
        }
    }

    #[cfg(target_os = "linux")]
    #[test]
    fn transfer_failures_and_unacknowledged_bytes_never_become_durable_successes() {
        use carrot_platform::transfer::{Transfer, TransferError};
        use std::io::ErrorKind;

        let root = TempDir::new();
        let store = JobStore::open(&root.0).unwrap();
        let source = root.0.join("log");
        fs::write(&source, b"original").unwrap();
        let work = |key| Submission {
            cancelable: true,
            ..single(key)
        };
        let submitted = store.submit_bound(work(1), [1; 32]).unwrap();
        let id = &submitted.job.job_id;
        store.start_bound(id).unwrap();
        let duplicate = store.submit_bound(work(1), [1; 32]).unwrap();
        assert!(!duplicate.created);
        assert_eq!(&duplicate.job.job_id, id);
        assert_eq!(
            store.submit_bound(work(1), [2; 32]),
            Err(JobError::Conflict)
        );

        // A real ENOSPC without filling the host filesystem.
        let mut full = fs::File::options().write(true).open("/dev/full").unwrap();
        let transfer = || Transfer::open(&root.0, "log", 8).unwrap();
        assert_eq!(
            transfer().copy_to(&mut full, |_| true),
            Err(TransferError::Io(ErrorKind::StorageFull))
        );
        store.finish(id, 0, 1).unwrap();
        let cancel = store.submit_bound(work(2), [2; 32]).unwrap().job.job_id;
        store.start_bound(&cancel).unwrap();
        let result = transfer().save_new(&root.0, "copy", |progress| {
            if progress.copied > 0 {
                store.request_cancel(&cancel).unwrap();
            }
            store.get(&cancel).unwrap().status == JobStatus::Running
        });
        assert_eq!(result, Err(TransferError::Cancelled));
        store.confirm_cancel(&cancel).unwrap();
        assert!(!root.0.join("copy").exists());

        let pending = store.submit_bound(work(3), [3; 32]).unwrap().job.job_id;
        store.start_bound(&pending).unwrap();
        transfer().save_new(&root.0, "copy", |_| true).unwrap();
        // Process stops after the bytes were written but before a receipt.
        drop(store);
        let store = JobStore::open(&root.0).unwrap();
        for (key, status) in [
            (1, JobStatus::Failed),
            (2, JobStatus::Canceled),
            (3, JobStatus::Interrupted),
        ] {
            let replay = store.submit_bound(work(key), [key as u8; 32]).unwrap();
            assert!(!replay.created);
            assert_eq!(replay.job.status, status);
            assert_eq!(replay.job.succeeded, 0);
        }
        assert_eq!(fs::read(&source).unwrap(), b"original");
        assert_eq!(fs::read(root.0.join("copy")).unwrap(), b"original");
    }

    #[test]
    fn git_detail_comes_from_the_receipt_and_never_enters_the_v1_ledger() {
        let dir = TempDir::new();
        let store = JobStore::open(&dir.0).unwrap();
        let git = |key| Submission {
            kind: JobKind::GitUpdate,
            ..single(key)
        };
        for (key, receipt, visible) in [
            (
                1,
                r#"["incomplete","not_required","install","123456789","abcdef012"]"#,
                true,
            ),
            (
                5,
                r#"["incomplete","saved","install","123456789","abcdef012",12]"#,
                true,
            ),
            (2, r#"["applied","saved"]"#, false),
            (3, r#""applied""#, false),
            (
                4,
                r#"["failed","not_required","install","","abcdef012"]"#,
                false,
            ),
        ] {
            let id = store.submit_bound(git(key), [1; 32]).unwrap().job.job_id;
            store.start_bound(&id).unwrap();
            assert!(store.get(&id).unwrap().git.is_none());
            store
                .finish_bound(&id, JobStatus::Failed, Some(receipt.into()))
                .unwrap();
            let detail = store.get(&id).unwrap().git;
            assert_eq!(detail.is_some(), visible, "{receipt}");
            if let Some(detail) = detail {
                assert_eq!(detail.outcome, GitOutcome::Incomplete);
                assert_eq!((&*detail.head, &*detail.target), ("123456789", "abcdef012"));
            }
        }
        let before = store.snapshot().unwrap();
        drop(store);
        let raw = fs::read_to_string(dir.0.join("jobs-v1.json")).unwrap();
        assert!(!raw.contains(r#""git":"#));
        assert_eq!(JobStore::open(&dir.0).unwrap().snapshot().unwrap(), before);
    }

    #[test]
    fn rows_of_a_newer_version_are_retired_and_the_others_stay() {
        let dir = TempDir::new();
        let store = JobStore::open(&dir.0).unwrap();
        for key in 1..=3 {
            let id = store.submit(single(key)).unwrap().job.job_id;
            store.finish(&id, 1, 0).unwrap();
        }
        drop(store);
        let path = dir.0.join("jobs-v1.json");
        let mut raw: serde_json::Value = serde_json::from_slice(&fs::read(&path).unwrap()).unwrap();
        raw["entries"][0]["job"]["kind"] = "a_new_kind".into();
        raw["entries"][1]["job"]["a_new_field"] = 1.into();
        fs::write(&path, raw.to_string()).unwrap();
        let store = JobStore::open(&dir.0).unwrap();
        assert_eq!(store.snapshot().unwrap().jobs.len(), 1);
        for key in [2, 3] {
            assert_eq!(store.submit(single(key)), Err(JobError::Conflict));
        }
        assert!(!store.submit(single(1)).unwrap().created);
    }

    #[test]
    fn a_copy_notice_is_one_completed_event_and_reopens_in_the_v1_ledger() {
        let dir = TempDir::new();
        let store = JobStore::open(&dir.0).unwrap();
        let (_, mut updates) = store.subscribe().unwrap();
        let job = store
            .notice(1, crate::jobs::JobNotice::SettingsCopied { count: 42 })
            .unwrap();
        assert_eq!(job.status, JobStatus::Succeeded);
        assert_eq!(
            updates.try_recv().unwrap().payload.jobs.as_slice(),
            std::slice::from_ref(&job)
        );
        assert!(updates.try_recv().is_err());
        drop(store);
        let raw: serde_json::Value =
            serde_json::from_slice(&fs::read(dir.0.join("jobs-v1.json")).unwrap()).unwrap();
        assert!(raw["entries"][0]["job"].get("notice").is_none());
        let reopened = JobStore::open(&dir.0).unwrap();
        assert_eq!(reopened.get(&job.job_id).unwrap(), job);
        assert_eq!(reopened.snapshot().unwrap().jobs, [job]);
        reopened.clear_finished().unwrap();
        assert!(reopened.snapshot().unwrap().jobs.is_empty());
    }

    #[test]
    fn read_only_captures_active_and_finished_jobs_without_recovery_or_publication() {
        let root = TempDir::new();
        let writer = JobStore::open(&root.0).unwrap();
        let active = writer.submit(submission(1)).unwrap().job;
        let id = writer.submit(single(2)).unwrap().job.job_id;
        let done = writer.finish(&id, 1, 0).unwrap();
        let path = root.0.join("jobs-v1.json");
        let before = fs::read(&path).unwrap();

        let reader = JobStore::read_only(&root.0).unwrap();
        assert!(!reader.writable());
        assert!(!reader.durable());
        let (initial, mut updates) = reader.subscribe().unwrap();
        assert_eq!(initial.cursor, 0);
        assert_eq!(initial.payload.jobs, [done, active.clone()]);
        assert_eq!(reader.submit(submission(3)), Err(JobError::Unavailable));
        assert_eq!(
            reader.request_cancel(&active.job_id),
            Err(JobError::Unavailable)
        );
        assert_eq!(reader.clear_finished(), Err(JobError::Unavailable));
        assert_eq!(fs::read(path).unwrap(), before);

        writer.finish(&active.job_id, 3, 0).unwrap();
        assert_eq!(reader.snapshot().unwrap(), *initial.payload);
        assert!(matches!(updates.try_recv(), Err(TryRecvError::Empty)));
    }

    #[test]
    fn bindings_survive_reopen_and_cannot_alias_legacy_keys() {
        let root = TempDir::new();
        let store = JobStore::open(&root.0).unwrap();
        assert!(store.durable());
        let legacy = store.submit(single(1)).unwrap().job;
        store.finish(&legacy.job_id, 1, 0).unwrap();
        drop(store);

        let store = JobStore::open(&root.0).unwrap();
        let digest = [0xfe; 32];
        assert_eq!(
            store.submit_bound(single(1), digest),
            Err(JobError::Conflict)
        );
        let id = store.submit_bound(single(2), digest).unwrap().job.job_id;
        store.start_bound(&id).unwrap();
        let done = store
            .finish_bound(&id, JobStatus::Succeeded, Some("applied".into()))
            .unwrap();
        drop(store);

        let store = JobStore::open(&root.0).unwrap();
        assert_eq!(store.submit(single(2)), Err(JobError::Conflict));
        let mut changed = digest;
        changed[31] ^= 1;
        assert_eq!(
            store.submit_bound(single(2), changed),
            Err(JobError::Conflict)
        );
        let retry = Submission {
            request_id: 99,
            ..single(2)
        };
        assert_eq!(
            store.submit_bound(retry, digest),
            Ok(Submitted {
                job: done,
                created: false
            })
        );
        assert_eq!(store.receipt(&id), Ok(Some("applied".into())));
        assert_eq!(store.clear_finished(), Ok(2));
        assert_eq!(store.receipt(&id), Err(JobError::NotFound));
        assert_eq!(store.submit_bound(retry, digest), Err(JobError::Conflict));
    }

    #[test]
    fn failed_completion_closes_stale_snapshots_and_recovers_as_interrupted() {
        let root = TempDir::new();
        let store = JobStore::open(&root.0).unwrap();
        let digest = [1; 32];
        let id = store.submit_bound(single(1), digest).unwrap().job.job_id;
        store.start_bound(&id).unwrap();
        let (_, mut live) = store.subscribe().unwrap();
        let obstacle = root.0.join(".jobs-v1.tmp");
        fs::create_dir(&obstacle).unwrap();
        assert_eq!(
            store.finish_bound(&id, JobStatus::Succeeded, Some("applied".into())),
            Err(JobError::Unavailable)
        );
        assert_eq!(store.snapshot(), Err(JobError::Unavailable));
        assert!(matches!(live.try_recv(), Err(TryRecvError::Closed)));
        drop(store);
        fs::remove_dir(obstacle).unwrap();

        let store = JobStore::open(&root.0).unwrap();
        let retry = store.submit_bound(single(1), digest).unwrap();
        assert!(!retry.created);
        assert_eq!(retry.job.job_id, id);
        assert_eq!(retry.job.status, JobStatus::Interrupted);
        assert_eq!(store.receipt(&id), Ok(None));
    }

    #[test]
    fn reopen_interrupts_unconfirmed_work_and_preserves_results_and_keys() {
        let root = TempDir::new();
        let store = JobStore::open(&root.0).unwrap();
        assert!(matches!(
            JobStore::open(&root.0),
            Err(JobError::Unavailable)
        ));
        let live = store.submit(submission(1)).unwrap().job.job_id;
        store.progress(&live, 0, 1).unwrap();
        store.request_cancel(&live).unwrap();
        let other = store.submit(submission(2)).unwrap().job;
        let finished = store.finish(&other.job_id, 2, 1).unwrap();
        drop(store);
        let state = root.0.join("jobs-v1.json");
        assert_eq!(
            fs::metadata(&state).unwrap().permissions().mode() & 0o777,
            0o600
        );
        let store = JobStore::open(&root.0).unwrap();
        let replay = store.submit(submission(1)).unwrap();
        assert!(!replay.created);
        assert_eq!(replay.job.status, JobStatus::Interrupted);
        assert_eq!(replay.job.failed, 1);
        let (initial, _) = store.subscribe().unwrap();
        assert_eq!(initial.cursor, 0);
        assert_eq!(*initial.payload, store.snapshot().unwrap());
        assert_eq!(store.snapshot().unwrap().jobs, [replay.job, finished]);
        assert_eq!(store.clear_finished(), Ok(2));
        drop(store);
        let store = JobStore::open(&root.0).unwrap();
        assert!(store.snapshot().unwrap().jobs.is_empty());
        assert_eq!(store.submit(submission(1)), Err(JobError::Conflict));
    }

    #[test]
    fn failed_replace_does_not_publish_and_invalid_storage_is_not_reinitialized() {
        let root = TempDir::new();
        let state = root.0.join("jobs-v1.json");
        let store = JobStore::open(&root.0).unwrap();
        let first = store.submit(submission(1)).unwrap().job;
        let (initial, mut live) = store.subscribe().unwrap();
        let before = fs::read(&state).unwrap();
        fs::create_dir(root.0.join(".jobs-v1.tmp")).unwrap();
        assert_eq!(
            store.request_cancel(&first.job_id),
            Err(JobError::Unavailable)
        );
        assert_eq!(store.get(&first.job_id).unwrap(), first);
        assert!(matches!(live.try_recv(), Err(TryRecvError::Empty)));
        assert_eq!(store.subscribe().unwrap().0.cursor, initial.cursor);
        assert_eq!(fs::read(&state).unwrap(), before);
        drop(store);
        let mut bad: serde_json::Value = serde_json::from_slice(&before).unwrap();
        bad["entries"][0]["job"]["request_id"] = "private text".into();
        for bytes in [
            serde_json::to_vec(&bad).unwrap(),
            vec![b' '; 33 * 1024],
            b"{".to_vec(),
        ] {
            fs::write(&state, &bytes).unwrap();
            assert!(matches!(
                JobStore::read_only(&root.0),
                Err(JobError::Unavailable)
            ));
            assert!(matches!(
                JobStore::open(&root.0),
                Err(JobError::Unavailable)
            ));
            assert_eq!(fs::read(&state).unwrap(), bytes);
        }
        fs::remove_file(&state).unwrap();
        let other = root.0.join("other.json");
        fs::write(&other, before).unwrap();
        symlink(other, state).unwrap();
        assert!(matches!(
            JobStore::open(&root.0),
            Err(JobError::Unavailable)
        ));
    }

    #[test]
    fn a_failed_completion_recovers_without_a_restart_when_storage_returns() {
        let root = TempDir::new();
        let store = JobStore::open(&root.0).unwrap();
        let id = store.submit(single(1)).unwrap().job.job_id;
        let (before, _) = store.subscribe().unwrap();
        let obstacle = root.0.join(".jobs-v1.tmp");
        fs::create_dir(&obstacle).unwrap();
        assert_eq!(store.finish(&id, 1, 0), Err(JobError::Unavailable));
        assert_eq!(store.snapshot(), Err(JobError::Unavailable));
        fs::remove_dir(obstacle).unwrap();

        // The result was never committed, so it is still not a success.
        assert_eq!(store.get(&id).unwrap().status, JobStatus::Interrupted);
        let (after, _) = store.subscribe().unwrap();
        assert!(after.cursor > before.cursor);
        assert!(store.submit(single(2)).unwrap().created);
        drop(store);
        let store = JobStore::open(&root.0).unwrap();
        assert_eq!(store.snapshot().unwrap().jobs.len(), 2);
    }

    #[test]
    fn interrupted_work_opens_while_storage_refuses_writes() {
        let root = TempDir::new();
        let store = JobStore::open(&root.0).unwrap();
        let id = store.submit(single(1)).unwrap().job.job_id;
        drop(store);
        let obstacle = root.0.join(".jobs-v1.tmp");
        fs::create_dir(&obstacle).unwrap();

        let store = JobStore::open(&root.0).unwrap();
        assert_eq!(store.get(&id).unwrap().status, JobStatus::Interrupted);
        assert_eq!(store.submit(single(2)), Err(JobError::Unavailable));
        fs::remove_dir(obstacle).unwrap();
        assert!(store.submit(single(2)).unwrap().created);
        drop(store);
        let store = JobStore::open(&root.0).unwrap();
        assert_eq!(store.get(&id).unwrap().status, JobStatus::Interrupted);
    }
}
