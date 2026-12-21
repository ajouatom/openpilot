use super::*;
use crate::http::{AutoCheck, RebootSignals, UPDATE_POLICY, router_with_maintenance};
use carrot_protocol::update::{GitOutcome, UpdateState};
use std::time::{Duration, Instant};

async fn set_policy(app: &Router, mode: &str) {
    let policy = json!({"auto_update_git_pull":true,"auto_update_reboot":mode});
    send(
        app,
        json_request(Method::PATCH, UPDATE_POLICY, &policy),
        StatusCode::OK,
    )
    .await;
}

#[tokio::test]
async fn scheduled_install_rechecks_the_remote_and_only_emits_one_verified_decision() {
    let f = Fixture::writable();
    let jobs = JobStore::memory();
    let (app, automatic) = router_with_maintenance(
        access(),
        jobs.clone(),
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
    let mut auto = automatic.unwrap();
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
