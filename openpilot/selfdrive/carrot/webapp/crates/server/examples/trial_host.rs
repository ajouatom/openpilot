//! PC integration fixture. Only the test runner creates this layout beside the example.
#[cfg(unix)]
#[tokio::main(flavor = "current_thread")]
async fn main() -> std::io::Result<()> {
    use carrot_protocol::jobs::JobKind;
    use carrot_web::{
        http::{Access, Dashcam, HostSources, SettingsRoot, VisionRelay, router_with_maintenance},
        jobs::{JobStore, Submission},
    };
    use std::{env, io};

    let executable = env::current_exe()?;
    let root = executable.with_file_name("fixture");
    let ledger = root.join("jobs");
    let mode = env::args().nth(1).unwrap_or_default();
    #[cfg(target_os = "linux")]
    if mode == "--pty-fixture" {
        return pty_fixture(&root.join("terminal/release"));
    }
    let params = SettingsRoot::read_only(root.join("params"), "d".into())
        .with_navigation(root.join("shm"), mode == "full");
    let params = match mode.as_str() {
        "seed" => {
            // Simulate the last process leaving a job in progress before a read-only visit.
            let jobs = JobStore::open(&ledger).unwrap();
            for key in 1..=2 {
                let entry = jobs
                    .submit(Submission {
                        request_id: key,
                        key,
                        kind: JobKind::Diagnostics,
                        total: 1,
                        cancelable: true,
                    })
                    .unwrap();
                if key == 1 {
                    jobs.finish(&entry.job.job_id, 1, 0).unwrap();
                }
            }
            return Ok(());
        }
        "read" => params,
        "brightness" => params.with_brightness(),
        "full" => params
            .with_settings()
            .with_history()
            .with_profiles()
            .with_restore()
            .with_intro()
            .with_stock()
            .with_mapbox()
            .with_ssh_lookup({
                // This example has no route to GitHub. Usernames are validated before lookup.
                let fixtures = root.join("github");
                move |name| {
                    std::fs::read(fixtures.join(format!("{name}.keys"))).map_err(|error| {
                        use axum::http::StatusCode;
                        match error.kind() {
                            io::ErrorKind::NotFound => StatusCode::NOT_FOUND,
                            io::ErrorKind::PermissionDenied => StatusCode::FORBIDDEN,
                            _ => StatusCode::BAD_GATEWAY,
                        }
                    })
                }
            })
            .with_sound(root.join("assets"), false)
            .with_recording()
            .with_vehicle(),
        _ => return Err(io::Error::other("expected seed, read, brightness or full")),
    };
    let full = mode == "full";
    let vision = match (full, env::args().nth(2)) {
        (true, Some(port)) => Some(VisionRelay::loopback(
            port.parse().map_err(io::Error::other)?,
        )),
        _ => None,
    };
    let jobs = if full {
        JobStore::open(&ledger)
    } else {
        JobStore::read_only(&ledger)
    }
    .unwrap();
    let port = |name: &str| {
        if !full {
            return None;
        }
        std::fs::read_to_string(root.join(name))
            .ok()?
            .trim()
            .parse::<u16>()
            .ok()
    };
    let dashcam = root
        .join("realdata")
        .is_dir()
        .then(|| Dashcam::new(root.join("realdata")).with_recent(root.join("data"), full));
    let folders = vec![root.join("videos"), root.join("Movies")];
    let recordings = folders
        .iter()
        .any(|path| path.is_dir())
        .then(|| carrot_platform::dashcam::recordings::Recordings::new(folders));
    let lifecycle = full && root.join("lifecycle").is_dir();
    let terminal = cfg!(target_os = "linux") && full && root.join("terminal").is_dir();
    let enabled = lifecycle || terminal;
    let recovery = root.join("recovery");
    // Model the installed app's exact authority while keeping TCP on loopback.
    let android = root.join("android-authority");
    let authority = if full && android.is_file() {
        Some(
            std::fs::read_to_string(android)?
                .trim()
                .parse()
                .map_err(io::Error::other)?,
        )
    } else {
        None
    };
    let listener = tokio::net::TcpListener::bind(("127.0.0.1", 0)).await?;
    let addr = listener.local_addr()?;
    let sources = HostSources {
        restore_assistant: authority.is_some(),
        assistant: port("assistant-port").map(carrot_web::http::AssistantRelay::trial),
        #[cfg(target_os = "linux")]
        assistant_media: Some(root.join("media")).filter(|dir| full && dir.is_dir()),
        #[cfg(target_os = "linux")]
        assistant_runtime: Some(root.join("assistant-runtime")).filter(|dir| full && dir.is_dir()),
        #[cfg(target_os = "linux")]
        terminal: terminal.then(|| {
            use carrot_web::http::Terminal;
            // Only a manual review host asks for the ordinary shell of the user who started it.
            let folder = root.join("terminal/login");
            if folder.is_dir() {
                return Terminal::login_shell(folder, addr);
            }
            Terminal::new(move || {
                let mut command = Terminal::command(&executable);
                command.arg("--pty-fixture");
                command
            })
        }),
        heartbeat: port("heartbeat-port").filter(|_| lifecycle).map(|port| {
            carrot_web::http::Heartbeat::new(
                format!("http://127.0.0.1:{port}/heartbeat"),
                "fixture".into(),
                7000,
            )
            .unwrap()
        }),
        power: (full && root.join("power").is_dir()).then(|| {
            let present = root.join("power/gpu-present");
            carrot_web::http::Power::new(
                root.join("data"),
                root.join("videos"),
                root.join("realdata"),
                move || std::fs::read(&present).is_ok_and(|signal| signal == b"1"),
            )
        }),
        diagnostics: (full && root.join("diagnostics").is_dir())
            .then(|| carrot_web::http::Diagnostics::trial(root.join("diagnostics"))),
        // A private bus with its own BlueZ, never the computer's radio.
        #[cfg(target_os = "linux")]
        bluetooth: env::var_os("CARROT_TRIAL_BLUETOOTH")
            .map(|_| carrot_web::http::Bluetooth::system(full)),
        #[cfg(target_os = "linux")]
        obd: root
            .join("obd_diag")
            .is_dir()
            .then(|| carrot_web::http::Obd::new(root.join("obd_diag"), full)),
        #[cfg(target_os = "linux")]
        ffmpeg: if full || recordings.is_some() {
            std::fs::read_to_string(root.join("ffmpeg"))
                .ok()
                .map(|path| path.trim().into())
        } else {
            None
        },
        recordings,
        delete_recordings: full,
        dashcam,
        uploads: full.then(|| carrot_web::http::UploadConfig::loopback(port("upload-notice-port"))),
        vision,
        legacy: port("legacy-port"),
        models: Some(carrot_platform::models::ModelFiles::new(
            &root,
            &root.join("models"),
            &root.join("catalog"),
        )),
        write_models: full,
        guide: Some(carrot_platform::TrainingGuide::open(&root.join("training")).unwrap()),
        repository: Some(root.join("checkout")),
        repository_lock: full.then(|| root.join("git.lock")),
        check_remote: full && (!enabled || recovery.is_dir()),
        recovery: (full && recovery.is_dir()).then(|| {
            let restarted = recovery.join("restarted");
            carrot_web::http::Recovery::rehearsal(&root.join("data"), move || {
                std::fs::write(&restarted, "")
            })
        }),
        write_update_policy: full,
        write_preferences: full,
        ..Default::default()
    };
    let (app, scheduler) = router_with_maintenance(
        Access::new(authority.unwrap_or(addr)),
        jobs,
        Some(root.join("data")),
        params,
        Default::default(),
        sources,
    );
    // Some requests are only accepted from the local network.
    let app = app.into_make_service_with_connect_info::<std::net::SocketAddr>();
    if !enabled {
        println!("http://{addr}");
        return axum::serve(listener, app).await;
    }
    use tokio::signal::unix::{SignalKind, signal};
    let mut term = signal(SignalKind::terminate())?;
    let owner = if lifecycle { "lifecycle" } else { "terminal" };
    let running = scheduler.start(&root.join(owner).join("owner.lock"))?;
    println!("http://{addr}");
    let result = axum::serve(listener, app)
        .with_graceful_shutdown(async move {
            term.recv().await;
        })
        .await;
    running.shutdown().await?;
    result
}

// Only this line protocol runs on the test PTY. Input never reaches a shell.
#[cfg(target_os = "linux")]
fn pty_fixture(release: &std::path::Path) -> std::io::Result<()> {
    use std::io::{self, BufRead, Read};
    use std::time::{Duration, Instant};

    let stdin = io::stdin();
    let mut input = stdin.lock();
    println!("fixture pid={}", std::process::id());
    loop {
        let mut line = String::new();
        input.by_ref().take(4096).read_line(&mut line)?;
        if !line.ends_with('\n') {
            return Ok(());
        }
        match line.trim_end() {
            "exit" => return Ok(()),
            "size" => {
                let size = rustix::termios::tcgetwinsize(&stdin)?;
                println!("size={}x{}", size.ws_col, size.ws_row);
            }
            "defer" => {
                // Let the runner disconnect all clients before producing more output.
                println!("waiting");
                let until = Instant::now() + Duration::from_secs(10);
                while !release.is_file() && Instant::now() < until {
                    std::thread::sleep(Duration::from_millis(20));
                }
                if release.is_file() {
                    println!("output while detached");
                }
            }
            text => println!("echo={text}"),
        }
    }
}

#[cfg(not(unix))]
fn main() {
    panic!("trial_host requires Unix");
}
