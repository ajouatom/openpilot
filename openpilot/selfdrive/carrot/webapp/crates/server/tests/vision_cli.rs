#![cfg(unix)]
use carrot_web::{
    http::{Access, CAMERA_TEST, DriveRelay, HostSources, SettingsRoot, router_with_sources},
    jobs::JobStore,
};
use std::process::Command;
use tokio::net::TcpListener;

#[tokio::test]
async fn terminal_and_browser_share_one_test() {
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let signaling = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let app = router_with_sources(
        Access::new(addr),
        JobStore::memory(),
        None,
        SettingsRoot::read_only(Default::default(), "d".into()),
        Default::default(),
        HostSources {
            drive: Some(DriveRelay::loopback(signaling.local_addr().unwrap().port())),
            ..Default::default()
        },
    );
    let server = tokio::spawn(async move { axum::serve(listener, app).await.unwrap() });
    tokio::task::spawn_blocking(move || {
        let cli = |args: &[&str]| {
            let out = Command::new(env!("CARGO_BIN_EXE_carrot-web"))
                .args(args)
                .arg("--port")
                .arg(addr.port().to_string())
                .output()
                .unwrap();
            assert!(
                out.status.success(),
                "{}",
                String::from_utf8_lossy(&out.stderr)
            );
            serde_json::from_slice::<serde_json::Value>(&out.stdout).unwrap()
        };
        assert_eq!(cli(&["vision_on"])["phase"], "running");
        let agent: ureq::Agent = ureq::Agent::config_builder().proxy(None).build().into();
        let current = agent
            .get(format!("http://{addr}{CAMERA_TEST}"))
            .call()
            .unwrap()
            .into_body()
            .read_to_string()
            .unwrap();
        assert_eq!(
            serde_json::from_str::<serde_json::Value>(&current).unwrap()["phase"],
            "running"
        );
        assert_eq!(cli(&["vision", "stop"])["phase"], "stopped");
        assert_eq!(cli(&["vision", "logs", "--lines", "1"])["phase"], "stopped");
        assert_eq!(cli(&["vision_off"])["events"].as_array().unwrap().len(), 2);
    })
    .await
    .unwrap();
    server.abort();
}
