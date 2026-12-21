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
}
