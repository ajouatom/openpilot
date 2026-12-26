use super::*;
use crate::http::{JOBS, SUBMIT_UPDATE};
use tokio::time::{Duration, timeout};

fn submit(body: &Value) -> Request {
    json_request(Method::POST, SUBMIT_UPDATE, body)
}

impl Fixture {
    fn durable_router(&self, writable: bool) -> Router {
        let dir = self.root.join("jobs");
        fs::create_dir_all(&dir).unwrap();
        Self::router(
            &self.root,
            &self.repo,
            writable,
            JobStore::open(&dir).unwrap(),
        )
    }
}

async fn supports_submit(app: &Router) -> bool {
    let caps = send(app, request(Method::GET, CAPABILITIES), StatusCode::OK).await;
    caps["supported_features"]
        .as_array()
        .unwrap()
        .contains(&json!("submit_update"))
}

async fn reconcile(app: &Router) -> Value {
    let req = request(Method::GET, &format!("{UPDATE_STATUS}?after_change=true"));
    send(app, req, StatusCode::OK).await
}

async fn jobs(app: &Router) -> Value {
    send(app, request(Method::GET, JOBS), StatusCode::OK).await["jobs"].take()
}

#[tokio::test]
async fn submission_requires_both_a_writable_checkout_and_durable_jobs() {
    let f = Fixture::writable();
    let body = apply::install(&f.local().await);
    // Vary the sources on the same ledger. Restart recovery is exercised separately.
    let dir = f.root.join("jobs");
    fs::create_dir(&dir).unwrap();
    let ledger = JobStore::open(&dir).unwrap();
    let read_checkout = Fixture::router(&f.root, &f.repo, false, ledger.clone());
    let read_jobs = Fixture::router(&f.root, &f.repo, true, JobStore::read_only(&dir).unwrap());
    for app in [&f.app, &read_checkout, &read_jobs] {
        assert!(!supports_submit(app).await);
        send(app, submit(&body), StatusCode::SERVICE_UNAVAILABLE).await;
    }
    send(
        &read_jobs,
        apply::post(&body),
        StatusCode::SERVICE_UNAVAILABLE,
    )
    .await;
    let app = Fixture::router(&f.root, &f.repo, true, ledger);
    assert!(supports_submit(&app).await);
    send(
        &app,
        submit(&json!({"key": "missing-fields"})),
        StatusCode::BAD_REQUEST,
    )
    .await;
    assert_eq!(jobs(&app).await, json!([]));
}

#[tokio::test]
async fn lost_acceptance_is_recovered_during_install_and_after_restart() {
    let f = Fixture::writable();
    commit(&f.remote, "1.1", "incoming");
    let body = apply::install(&f.check().await);
    let app = f.durable_router(true);
    f.pause_upload();
    let retry = timeout(Duration::from_secs(8), async {
        let response = app.clone().oneshot(submit(&body)).await.unwrap();
        assert_eq!(response.status(), StatusCode::ACCEPTED);
        let original = response.headers()["x-request-id"].clone();
        drop(response);
        let saved = fs::read_to_string(f.root.join("jobs/jobs-v1.json")).unwrap();
        f.wait_for_upload().await;
        let job = send(&app, submit(&body), StatusCode::ACCEPTED).await;
        assert_eq!(job["request_id"], original.to_str().unwrap());
        assert!(saved.contains(job["job_id"].as_str().unwrap()));
        assert_eq!(job["kind"], "git_update");
        assert_eq!(job["status"], "running");
        assert_eq!(job["succeeded"], 0);
        assert_eq!(jobs(&app).await, json!([job]));
        job
    })
    .await;
    f.release_upload();
    let job = retry.expect("acceptance or duplicate waited for the installation");
    assert_eq!(reconcile(&app).await["head"], body["target"]);
    let path = format!("{JOBS}/{}", job["job_id"].as_str().unwrap());
    let finished = send(&app, request(Method::GET, &path), StatusCode::OK).await;
    assert_eq!(finished["status"], "succeeded");
    assert_eq!(finished["succeeded"], 1);
    let short = |key: &str| body[key].as_str().unwrap()[..9].to_owned();
    assert_eq!(
        finished["git"],
        json!({"action": "install", "outcome": "applied",
            "head": short("head"), "target": short("target")})
    );
    drop(app);

    let app = f.durable_router(true);
    assert_eq!(
        send(&app, submit(&body), StatusCode::ACCEPTED).await,
        finished
    );
    let result = send(&app, apply::post(&body), StatusCode::OK).await;
    assert_eq!(result["job_id"], job["job_id"]);
    assert_eq!(result["outcome"], "applied");
    assert_eq!(result["install_record"], "saved");
    assert_eq!(result["job_receipt"], "saved");
    assert_eq!(result["head"], body["target"]);
    // A historical success must not claim a later checkout is the requested target.
    commit(&f.repo, "local", "changed after installation");
    let later = git(&f.repo, &["rev-parse", "HEAD"]);
    let stale = send(&app, apply::post(&body), StatusCode::OK).await;
    assert_eq!(stale["job_id"], job["job_id"]);
    assert_eq!(stale["outcome"], "unknown");
    assert_eq!(stale["install_record"], "saved");
    assert_eq!(stale["job_receipt"], "saved");
    assert_eq!(stale["head"], later);
    for (field, other) in [
        ("action", json!("switch")),
        ("branch", json!("other")),
        ("name", json!("mirror/other")),
        ("head", body["target"].clone()),
        ("target", body["head"].clone()),
    ] {
        let mut changed = body.clone();
        changed[field] = other;
        send(&app, submit(&changed), StatusCode::CONFLICT).await;
    }
    git(
        &f.root,
        &["clone", "-qo", "mirror", "private remote", "other"],
    );
    let other = f.root.join("other");
    git(&other, &["branch", "-m", "device"]);
    git(&f.repo, &["remote", "set-url", "mirror", "../other"]);
    send(&app, submit(&body), StatusCode::CONFLICT).await;
    drop(app);
    // A second checkout still points at the original upstream and the same tip.
    let store = JobStore::open(&f.root.join("jobs")).unwrap();
    let other_app = Fixture::router(&f.root, &other, true, store);
    send(&other_app, submit(&body), StatusCode::CONFLICT).await;
    assert_eq!(jobs(&other_app).await, json!([finished]));
}

#[tokio::test]
async fn simultaneous_receipts_share_one_queue_entry_and_revalidate_the_repository() {
    let f = Fixture::writable();
    commit(&f.remote, "1.1", "incoming");
    let body = apply::install(&f.check().await);
    let app = f.durable_router(true);
    f.pause_upload();
    let check = send(
        &app,
        request(Method::POST, CHECK_UPDATE),
        StatusCode::CONFLICT,
    );
    let receive = async {
        f.wait_for_upload().await;
        let receipts = timeout(Duration::from_secs(5), async {
            tokio::join!(
                send(&app, submit(&body), StatusCode::ACCEPTED),
                send(&app, submit(&body), StatusCode::ACCEPTED)
            )
        })
        .await;
        git(&f.repo, &["remote", "set-url", "mirror", "../changed"]);
        f.release_upload();
        let (first, second) = receipts.expect("admission waited for the remote check");
        assert_eq!(first, second);
        assert_eq!(first["status"], "queued");
        first
    };
    let (_, job) = tokio::join!(check, receive);
    assert_eq!(reconcile(&app).await["head"], body["head"]);
    let current = jobs(&app).await;
    assert_eq!(current.as_array().unwrap().len(), 1);
    assert_eq!(current[0]["job_id"], job["job_id"]);
    assert_eq!(current[0]["status"], "failed");
    assert_eq!(
        fs::read_to_string(f.repo.join(".git/calls")).unwrap(),
        "x\n"
    );
}

#[tokio::test]
async fn failed_acceptance_prevents_execution_and_failed_completion_stays_unconfirmed() {
    let f = Fixture::writable();
    commit(&f.remote, "1.1", "incoming");
    let body = apply::install(&f.check().await);
    let app = f.durable_router(true);
    let staging = f.root.join("jobs/.jobs-v1.tmp");
    fs::create_dir(&staging).unwrap();
    send(&app, submit(&body), StatusCode::SERVICE_UNAVAILABLE).await;
    assert_eq!(reconcile(&app).await["head"], body["head"]);
    assert_eq!(git(&f.repo, &["rev-parse", "HEAD"]), body["head"]);
    assert_eq!(jobs(&app).await, json!([]));
    fs::remove_dir(&staging).unwrap();

    // Fail only the final ledger write, after this same key has been accepted.
    f.pause_upload();
    let (result, ()) = tokio::join!(send(&app, apply::post(&body), StatusCode::OK), async {
        f.wait_for_upload().await;
        fs::create_dir(&staging).unwrap();
        f.release_upload();
    });
    assert_eq!(result["outcome"], "applied");
    assert_eq!(result["install_record"], "saved");
    assert_eq!(result["job_receipt"], "failed");
    assert_eq!(result["branch"], body["branch"]);
    assert_eq!(result["head"], body["target"]);
    assert_eq!(git(&f.repo, &["rev-parse", "HEAD"]), body["target"]);
    drop(app);
    fs::remove_dir(staging).unwrap();
    let app = f.durable_router(true);
    let replay = send(&app, submit(&body), StatusCode::ACCEPTED).await;
    assert_eq!(replay["job_id"], result["job_id"]);
    assert_eq!(replay["status"], "interrupted");
    assert_eq!(replay["succeeded"], 0);
    assert_eq!(replay["failed"], 0);
    let observed = send(&app, apply::post(&body), StatusCode::OK).await;
    assert_eq!(observed["job_id"], result["job_id"]);
    assert_eq!(observed["head"], body["target"]);
    for field in ["outcome", "install_record", "job_receipt"] {
        assert_eq!(observed[field], "unknown");
    }
}

#[tokio::test]
async fn timestamp_failure_survives_restart_without_retrying_the_write() {
    let f = Fixture::writable();
    commit(&f.remote, "1.1", "incoming");
    let body = apply::install(&f.check().await);
    let app = f.durable_router(true);
    let state = f.root.join("state/git.json");
    fs::create_dir_all(&state).unwrap();
    let result = send(&app, apply::post(&body), StatusCode::OK).await;
    assert_eq!(result["outcome"], "applied");
    assert_eq!(result["head"], body["target"]);
    assert_eq!(result["branch"], body["branch"]);
    assert_eq!(result["install_record"], "failed");
    assert_eq!(result["job_receipt"], "saved");
    assert_eq!(jobs(&app).await[0]["status"], "succeeded");
    drop(app);
    fs::remove_dir(&state).unwrap();
    let app = f.durable_router(true);
    assert_eq!(send(&app, apply::post(&body), StatusCode::OK).await, result);
    assert!(!state.exists());
    drop(app);

    // A legacy job recorded only the checkout result. Do not treat that as
    // evidence the install timestamp was written or issue a new write.
    let path = f.root.join("jobs/jobs-v1.json");
    let mut ledger: Value = serde_json::from_slice(&fs::read(&path).unwrap()).unwrap();
    ledger["entries"][0]["receipt"] = json!(r#""applied""#);
    fs::write(path, serde_json::to_vec(&ledger).unwrap()).unwrap();
    let app = f.durable_router(true);
    let legacy = send(&app, apply::post(&body), StatusCode::OK).await;
    assert_eq!(legacy["job_id"], result["job_id"]);
    assert_eq!(legacy["outcome"], "applied");
    assert_eq!(legacy["install_record"], "unknown");
    assert_eq!(legacy["job_receipt"], "saved");
    assert!(!state.exists());
}
