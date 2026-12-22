use super::*;
use crate::http::{
    AutoCheck, AutomaticUpdates, RebootSignals, UPDATE_POLICY, router_with_maintenance,
};
use crate::update::Updates;
use carrot_protocol::ErrorCode;
use carrot_protocol::update::{GitOutcome, GitRecord, UpdateState};
use std::{
    sync::{
        Arc,
        atomic::{AtomicBool, AtomicUsize, Ordering},
    },
    time::{Duration, Instant},
};
use tokio::sync::watch;

async fn set_policy(app: &Router, mode: &str) {
    let current = send(app, request(Method::GET, UPDATE_POLICY), StatusCode::OK).await;
    for (key, value) in [
        ("auto_update_git_pull", json!(true)),
        ("auto_update_reboot", json!(mode)),
    ] {
        if current[key] != value {
            let patch = json!({(key): {"expected":current[key],"value":value}});
            send(
                app,
                json_request(Method::PATCH, UPDATE_POLICY, &patch),
                StatusCode::OK,
            )
            .await;
        }
    }
}

fn scheduler(f: &Fixture, jobs: JobStore) -> (Router, AutomaticUpdates) {
    let (app, maintenance) = router_with_maintenance(
        access(),
        jobs,
        Some(f.root.clone()),
        SettingsRoot::read_only(f.root.clone(), "d".into()),
        Default::default(),
        HostSources {
            check_remote: true,
            write_update_policy: true,
            repository: Some(f.repo.clone()),
            repository_lock: Some(f.root.join("git.lock")),
            ..Default::default()
        },
    );
    (app, maintenance.automatic.unwrap())
}

fn updates(f: &Fixture, check_remote: bool, writable: bool) -> Updates {
    Updates::new(
        f.repo.clone(),
        writable.then(|| f.root.join("git.lock")),
        Some(f.root.clone()),
        check_remote,
        JobStore::memory(),
    )
}

#[tokio::test]
async fn polling_shares_status_without_granting_install_permission() {
    let f = Fixture::writable();
    f.pause_upload_after(10);
    f.release_upload();
    let calls = f.repo.join(".git/calls");
    let local = updates(&f, false, true);
    assert!(matches!(
        local.poll(None, Arc::new(|| true)).await.unwrap(),
        AutoCheck::Disabled
    ));
    assert!(!calls.exists());
    let writable = updates(&f, true, true);
    let mut auto = AutomaticUpdates::new(&writable).unwrap();
    writable
        .poll(Some(&mut auto), Arc::new(|| true))
        .await
        .unwrap();
    assert!(writable.status(false).await.unwrap().checked_at.is_some());
    assert_eq!(fs::read_to_string(calls).unwrap(), "x\n");

    let head = git(&f.repo, &["rev-parse", "HEAD"]);
    commit(&f.remote, "1.1", "incoming");
    set_policy(&f.app, "park").await;
    let read_only = updates(&f, true, false);
    assert!(AutomaticUpdates::new(&read_only).is_none());
    assert!(matches!(
        read_only.poll(None, Arc::new(|| true)).await.unwrap(),
        AutoCheck::Compared(UpdateState::Available)
    ));
    assert!(matches!(
        writable
            .poll(Some(&mut auto), Arc::new(|| false))
            .await
            .unwrap(),
        AutoCheck::Compared(UpdateState::Available)
    ));
    assert_eq!(git(&f.repo, &["rev-parse", "HEAD"]), head);
    let AutoCheck::Finished(result) = writable
        .poll(Some(&mut auto), Arc::new(|| true))
        .await
        .unwrap()
    else {
        panic!()
    };
    assert_eq!(result.outcome, GitOutcome::Applied);
    commit(&f.remote, "1.2", "next");
    assert!(matches!(
        writable
            .poll(Some(&mut auto), Arc::new(|| true))
            .await
            .unwrap(),
        AutoCheck::Compared(UpdateState::Available)
    ));
    let status = writable.status(false).await.unwrap();
    assert_eq!(Some(status.head), result.head);
    assert_eq!(status.target, Some(git(&f.remote, &["rev-parse", "HEAD"])));
}

#[tokio::test]
async fn losing_manager_during_preparation_prevents_install() {
    let f = Fixture::writable();
    let service = updates(&f, true, true);
    let mut auto = AutomaticUpdates::new(&service).unwrap();
    set_policy(&f.app, "park").await;
    let head = git(&f.repo, &["rev-parse", "HEAD"]);
    commit(&f.remote, "1.1", "incoming");
    f.pause_upload_after(1);
    let ready = Arc::new(AtomicBool::new(true));
    let live = ready.clone();
    let check = service.poll(
        Some(&mut auto),
        Arc::new(move || live.load(Ordering::SeqCst)),
    );
    let (check, ()) = tokio::join!(check, async {
        f.wait_for_upload().await;
        ready.store(false, Ordering::SeqCst);
        f.release_upload();
    });
    let AutoCheck::Finished(result) = check.unwrap() else {
        panic!()
    };
    assert_eq!(result.outcome, GitOutcome::Conflict);
    assert_eq!(git(&f.repo, &["rev-parse", "HEAD"]), head);
    assert!(!f.root.join("state/git.json").exists());
}

#[tokio::test]
async fn reboot_request_rechecks_live_signals_and_consumes_even_a_failed_write() {
    use rustix::fs::{FlockOperation, flock};

    let f = Fixture::writable();
    let (app, mut auto) = scheduler(&f, JobStore::memory());
    set_policy(&app, "park").await;
    let parked = RebootSignals {
        engaged: Some(false),
        parked: Some(true),
        ..Default::default()
    };
    let (stop, shutdown) = watch::channel(false);
    let requests = Arc::new(AtomicUsize::new(0));
    let written = requests.clone();
    let lock = f.root.join("git.lock");
    let request = Arc::new(move || {
        let file = fs::File::open(&lock).unwrap();
        assert_eq!(
            flock(&file, FlockOperation::NonBlockingLockExclusive),
            Err(rustix::io::Errno::WOULDBLOCK)
        );
        written.fetch_add(1, Ordering::SeqCst);
        Err(ErrorCode::Unavailable)
    });
    let fresh = Arc::new(move || Some(parked));
    commit(&f.remote, "1.1", "incoming");
    auto.check().await.unwrap();
    let first = AtomicBool::new(true);
    let disconnect = Arc::new(move || first.swap(false, Ordering::SeqCst).then_some(parked));
    assert!(
        !auto
            .observe_reboot(
                Instant::now(),
                disconnect,
                request.clone(),
                shutdown.clone()
            )
            .await
            .unwrap()
    );
    assert!(
        !auto
            .observe_reboot(
                Instant::now(),
                fresh.clone(),
                request.clone(),
                shutdown.clone()
            )
            .await
            .unwrap()
    );
    assert_eq!(requests.load(Ordering::SeqCst), 0);

    commit(&f.remote, "1.2", "next");
    auto.check().await.unwrap();
    assert_eq!(
        auto.observe_reboot(
            Instant::now(),
            fresh.clone(),
            request.clone(),
            shutdown.clone()
        )
        .await,
        Err(ErrorCode::Unavailable)
    );
    assert!(
        !auto
            .observe_reboot(Instant::now(), fresh, request.clone(), shutdown.clone())
            .await
            .unwrap()
    );
    assert_eq!(requests.load(Ordering::SeqCst), 1);

    commit(&f.remote, "1.3", "shutdown");
    auto.check().await.unwrap();
    let first = AtomicBool::new(true);
    let stopping = Arc::new(move || {
        if !first.swap(false, Ordering::SeqCst) {
            stop.send(true).unwrap();
        }
        Some(parked)
    });
    assert!(
        !auto
            .observe_reboot(Instant::now(), stopping, request, shutdown)
            .await
            .unwrap()
    );
    assert_eq!(requests.load(Ordering::SeqCst), 1);
}

#[tokio::test]
async fn scheduled_install_rechecks_the_remote_and_only_emits_one_verified_decision() {
    let f = Fixture::writable();
    let jobs = JobStore::memory();
    let (app, mut auto) = scheduler(&f, jobs.clone());
    let initial = git(&f.repo, &["rev-parse", "HEAD"]);
    commit(&f.remote, "1.1", "remote");
    assert!(matches!(auto.check().await.unwrap(), AutoCheck::Disabled));
    assert_eq!(git(&f.repo, &["rev-parse", "HEAD"]), initial);
    set_policy(&app, "disengaged").await;
    let target = git(&f.remote, &["rev-parse", "HEAD"]);
    let AutoCheck::Finished(actual) = auto.check().await.unwrap() else {
        panic!()
    };
    assert_eq!(actual.outcome, GitOutcome::Applied);
    assert_eq!(actual.install_record, GitRecord::Saved);
    assert_eq!(actual.job_receipt, GitRecord::Saved);
    assert_eq!(actual.head, Some(target.clone()));
    assert_eq!(jobs.snapshot().unwrap().jobs[0].succeeded, 1);
    assert!(matches!(
        auto.check().await.unwrap(),
        AutoCheck::Compared(UpdateState::Current)
    ));
    let now = Instant::now();
    let off = RebootSignals {
        engaged: Some(false),
        ..Default::default()
    };
    assert!(auto.take_reboot(off, now).await.unwrap().is_none());
    assert!(
        auto.take_reboot(Default::default(), now + Duration::from_millis(900))
            .await
            .unwrap()
            .is_none()
    );
    assert!(
        auto.take_reboot(off, now + Duration::from_secs(1))
            .await
            .unwrap()
            .is_none()
    );
    assert_eq!(
        auto.take_reboot(off, now + Duration::from_secs(2))
            .await
            .unwrap(),
        Some(target)
    );
    assert!(
        auto.take_reboot(off, now + Duration::from_secs(3))
            .await
            .unwrap()
            .is_none()
    );
    set_policy(&app, "park").await;
    commit(&f.remote, "1.2", "second");
    assert!(matches!(
        auto.check().await.unwrap(),
        AutoCheck::Finished(_)
    ));
    let parked = RebootSignals {
        parked: Some(true),
        ..off
    };
    assert!(auto.take_reboot(off, now).await.unwrap().is_none());
    set_policy(&app, "off").await;
    assert!(auto.take_reboot(parked, now).await.unwrap().is_none());
    set_policy(&app, "park").await;
    commit(&f.remote, "1.3", "third");
    assert!(matches!(
        auto.check().await.unwrap(),
        AutoCheck::Finished(_)
    ));
    git(&f.repo, &["switch", "--detach"]);
    assert!(auto.take_reboot(parked, now).await.unwrap().is_none());
    git(&f.repo, &["switch", "device"]);
    assert!(auto.take_reboot(parked, now).await.unwrap().is_none());
    commit(&f.remote, "1.4", "fourth");
    assert!(matches!(
        auto.check().await.unwrap(),
        AutoCheck::Finished(_)
    ));
    assert_eq!(
        auto.take_reboot(parked, now).await.unwrap(),
        Some(git(&f.remote, &["rev-parse", "HEAD"]))
    );
    assert_eq!(jobs.snapshot().unwrap().jobs.len(), 4);
    fs::rename(&f.remote, f.root.join("offline")).unwrap();
    assert!(matches!(
        auto.check().await.unwrap(),
        AutoCheck::Compared(UpdateState::Offline)
    ));
    assert_eq!(jobs.snapshot().unwrap().jobs.len(), 4);
}

#[tokio::test]
async fn an_unsaved_install_or_failed_observation_cannot_arm_a_later_reboot() {
    let f = Fixture::writable();
    let (app, mut auto) = scheduler(&f, JobStore::memory());
    set_policy(&app, "park").await;
    let parked = RebootSignals {
        engaged: Some(false),
        parked: Some(true),
        ..Default::default()
    };
    let state = f.root.join("state/git.json");
    fs::create_dir(&state).unwrap();
    commit(&f.remote, "1.1", "timestamp blocked");
    let AutoCheck::Finished(result) = auto.check().await.unwrap() else {
        panic!()
    };
    assert_eq!(result.outcome, GitOutcome::Applied);
    assert_eq!(result.install_record, GitRecord::Failed);
    assert_eq!(result.job_receipt, GitRecord::Saved);
    fs::remove_dir(state).unwrap();
    assert!(matches!(
        auto.check().await.unwrap(),
        AutoCheck::Compared(UpdateState::Current)
    ));
    assert!(
        auto.take_reboot(parked, Instant::now())
            .await
            .unwrap()
            .is_none()
    );

    commit(&f.remote, "1.2", "verified install");
    assert!(matches!(
        auto.check().await.unwrap(),
        AutoCheck::Finished(_)
    ));
    let policy = f.root.join("state/web_settings.json");
    let settings = fs::read(&policy).unwrap();
    fs::write(&policy, "{").unwrap();
    assert!(auto.take_reboot(parked, Instant::now()).await.is_err());
    fs::write(policy, settings).unwrap();
    assert!(
        auto.take_reboot(parked, Instant::now())
            .await
            .unwrap()
            .is_none()
    );
}

#[tokio::test]
async fn automatic_install_respects_policy_revoked_during_preparation() {
    let f = Fixture::writable();
    let (app, mut auto) = scheduler(&f, JobStore::memory());
    set_policy(&app, "park").await;
    let head = git(&f.repo, &["rev-parse", "HEAD"]);
    commit(&f.remote, "1.1", "incoming");
    f.pause_upload_after(1);
    let (check, ()) = tokio::join!(auto.check(), async {
        f.wait_for_upload().await;
        let policy = json!({"auto_update_git_pull":{"expected":true,"value":false}});
        send(
            &app,
            json_request(Method::PATCH, UPDATE_POLICY, &policy),
            StatusCode::OK,
        )
        .await;
        f.release_upload();
    });
    let AutoCheck::Finished(result) = check.unwrap() else {
        panic!()
    };
    assert_eq!(result.outcome, GitOutcome::Conflict);
    assert_eq!(result.install_record, GitRecord::NotRequired);
    assert_eq!(git(&f.repo, &["rev-parse", "HEAD"]), head);
    assert!(!f.root.join("state/git.json").exists());
}

#[tokio::test]
async fn a_failed_completion_receipt_does_not_arm_a_reboot() {
    let f = Fixture::writable();
    let dir = f.root.join("jobs");
    fs::create_dir(&dir).unwrap();
    let (app, mut auto) = scheduler(&f, JobStore::open(&dir).unwrap());
    set_policy(&app, "park").await;
    commit(&f.remote, "1.1", "incoming");
    f.pause_upload_after(1);
    let (check, ()) = tokio::join!(auto.check(), async {
        f.wait_for_upload().await;
        fs::create_dir(dir.join(".jobs-v1.tmp")).unwrap();
        f.release_upload();
    });
    let AutoCheck::Finished(result) = check.unwrap() else {
        panic!()
    };
    assert_eq!(result.outcome, GitOutcome::Applied);
    assert_eq!(result.install_record, GitRecord::Saved);
    assert_eq!(result.job_receipt, GitRecord::Failed);
    let parked = RebootSignals {
        engaged: Some(false),
        parked: Some(true),
        ..Default::default()
    };
    assert!(
        auto.take_reboot(parked, Instant::now())
            .await
            .unwrap()
            .is_none()
    );
}

#[tokio::test]
async fn remote_checks_break_sample_continuity_and_unfinished_checkouts_cancel_reboot() {
    let f = Fixture::writable();
    let (app, mut auto) = scheduler(&f, JobStore::memory());
    set_policy(&app, "disengaged").await;
    commit(&f.remote, "1.1", "incoming");
    let AutoCheck::Finished(result) = auto.check().await.unwrap() else {
        panic!()
    };
    assert_eq!(result.outcome, GitOutcome::Applied);
    let off = RebootSignals {
        engaged: Some(false),
        ..Default::default()
    };
    let at = Instant::now();
    assert!(auto.take_reboot(off, at).await.unwrap().is_none());
    assert!(matches!(
        auto.check().await.unwrap(),
        AutoCheck::Compared(UpdateState::Current)
    ));
    assert!(
        auto.take_reboot(off, at + Duration::from_secs(2))
            .await
            .unwrap()
            .is_none()
    );
    let marker = f.repo.join(".git/index.lock");
    fs::write(&marker, "another checkout").unwrap();
    assert!(
        auto.take_reboot(off, at + Duration::from_secs(3))
            .await
            .unwrap()
            .is_none()
    );
    fs::remove_file(marker).unwrap();
    assert!(
        auto.take_reboot(off, at + Duration::from_secs(4))
            .await
            .unwrap()
            .is_none()
    );
}
