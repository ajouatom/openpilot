use super::{
    download_range::{Plan, Query},
    download_stream, MetadataFiles, Service,
};
use crate::{
    config::Config, http::Application, params::Backend, web_sound::Shutdown,
    web_sound_http::Sessions,
};
use chrono::{FixedOffset, NaiveDateTime};
use http_body_util::BodyExt;
use hyper::{service::service_fn, StatusCode};
use hyper_util::rt::TokioIo;
use serde_json::{json, Value};
use std::{
    fs::{self, File, FileTimes},
    os::unix::fs::symlink,
    path::Path,
    sync::Arc,
    time::{Duration, UNIX_EPOCH},
};
use tokio::{net::TcpListener, sync::watch, task::JoinHandle};

const SAMPLE: &str = "start=2026-12-11T13:22&end=2026-12-11T13:24";
const ROUTE: &str = "00000496--3b77d7a29c";

fn epoch(value: &str) -> i64 {
    NaiveDateTime::parse_from_str(&format!("2026-12-11T{value}"), "%Y-%m-%dT%H:%M:%S")
        .unwrap()
        .and_local_timezone(FixedOffset::east_opt(9 * 3600).unwrap())
        .unwrap()
        .timestamp()
}

fn add(root: &Path, segment: &str, end: &str, files: &[(&str, &[u8])]) {
    let folder = root.join(segment);
    fs::create_dir_all(&folder).unwrap();
    for (name, bytes) in files {
        let path = folder.join(name);
        fs::write(&path, bytes).unwrap();
        let modified = UNIX_EPOCH + Duration::from_secs(epoch(end) as u64);
        File::open(path)
            .unwrap()
            .set_times(FileTimes::new().set_modified(modified))
            .unwrap();
    }
}

struct Server {
    task: JoinHandle<()>,
    url: String,
    client: reqwest::Client,
}

impl Server {
    async fn start(root: &Path) -> Self {
        let config = Config::at(root, &root.join("data"), &root.join("settings"));
        let mut app = Application::new(config.clone(), Backend::memory(config.state));
        let state = Arc::get_mut(&mut app).unwrap();
        state.dashcam =
            Service::for_test(root.join("realdata"), root.join("read.json"), None, None);
        state.dashcam_metadata = MetadataFiles::for_test(Arc::clone(&state.dashcam), Vec::new());
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let url = format!("http://{}/api/dashcam", listener.local_addr().unwrap());
        let task = tokio::spawn(async move {
            let (_shutdown, receiver) = watch::channel(Shutdown::Running);
            let (sessions, _launches) = Sessions::channel(receiver);
            while let Ok((socket, _)) = listener.accept().await {
                let app = Arc::clone(&app);
                let sessions = sessions.clone();
                tokio::spawn(async move {
                    let service = service_fn(move |request| {
                        crate::http_route::route(request, Arc::clone(&app), sessions.clone())
                    });
                    let _ = hyper::server::conn::http1::Builder::new()
                        .preserve_raw_conditional_headers(true)
                        .serve_connection(TokioIo::new(socket), service)
                        .await;
                });
            }
        });
        let client = reqwest::Client::builder()
            .no_proxy()
            .timeout(Duration::from_secs(5))
            .build()
            .unwrap();
        Self { task, url, client }
    }

    fn get(&self, path: &str) -> reqwest::RequestBuilder {
        self.client.get(format!("{}/{path}", self.url))
    }
}

impl Drop for Server {
    fn drop(&mut self) {
        self.task.abort();
    }
}

async fn payload(response: reqwest::Response) -> Value {
    assert_eq!(response.status(), StatusCode::OK);
    serde_json::from_slice(&response.bytes().await.unwrap()).unwrap()
}

fn tar_members(mut bytes: &[u8]) -> Vec<(&str, &[u8])> {
    let mut members = Vec::new();
    while bytes[..512].iter().any(|&byte| byte != 0) {
        let name = bytes[..100].split(|&byte| byte == 0).next().unwrap();
        let name = std::str::from_utf8(name).unwrap();
        let length = std::str::from_utf8(&bytes[124..135]).unwrap();
        let size = usize::from_str_radix(length, 8).unwrap();
        assert_eq!(bytes[156], b'0');
        members.push((name, &bytes[512..512 + size]));
        bytes = &bytes[512 + size.next_multiple_of(512)..];
    }
    assert_eq!(bytes, &[0; 1024]);
    members
}

#[tokio::test]
async fn log_only_range_uses_kst_and_keeps_both_overlapping_edges() {
    let temp = tempfile::tempdir().unwrap();
    for (index, minute) in (82..=86).zip(21..=25) {
        add(
            &temp.path().join("realdata"),
            &format!("{ROUTE}--{index}"),
            &format!("13:{minute}:13"),
            &[("rlog.zst", index.to_string().as_bytes())],
        );
    }
    let server = Server::start(temp.path()).await;
    let routes = payload(server.get("routes").send().await.unwrap()).await;
    assert_eq!(
        routes["routes"][0]["segmentTimes"][format!("{ROUTE}--83")]["startEpoch"],
        epoch("13:21:13")
    );

    let query = format!("{SAMPLE}&kind=rlog&kind=road&kind=wide&kind=rlog");
    let plan = payload(
        server
            .get(&format!("download-preview?{query}"))
            .send()
            .await
            .unwrap(),
    )
    .await;
    let segments: Vec<_> = (83..=85).map(|index| format!("{ROUTE}--{index}")).collect();
    assert_eq!(
        plan["requested"],
        json!({"startEpoch": epoch("13:22:00"), "endEpoch": epoch("13:24:00")})
    );
    assert_eq!(plan["kinds"], json!(["road", "wide", "rlog"]));
    assert_eq!(
        plan["segments"]
            .as_array()
            .unwrap()
            .iter()
            .map(|item| item["segment"].as_str().unwrap())
            .collect::<Vec<_>>(),
        segments
    );
    assert_eq!(
        plan["included"],
        json!([{"startEpoch": epoch("13:21:13"), "endEpoch": epoch("13:24:13")}])
    );
    assert_eq!(plan["gaps"], json!([]));
    assert_eq!(plan["missing"], json!({"road": 3, "wide": 3, "rlog": 0}));
    assert_eq!(plan["bytes"], 6);
    assert_eq!(plan["fileCount"], 3);

    let archive = server
        .get(&format!("download-range?{query}"))
        .send()
        .await
        .unwrap();
    assert_eq!(archive.status(), StatusCode::OK);
    assert_eq!(archive.headers()["content-type"], "application/x-tar");
    assert_eq!(
        archive.headers()["content-disposition"],
        "attachment; filename=\"carrot-20261211-132200_20261211-132400-KST.tar\""
    );
    assert_eq!(archive.headers()["cache-control"], "no-store");
    assert_eq!(archive.headers()["x-content-type-options"], "nosniff");
    let bytes = archive.bytes().await.unwrap();
    let members = tar_members(&bytes);
    assert_eq!(members.len(), 4);
    for ((name, bytes), segment) in members.iter().zip(segments) {
        assert_eq!(*name, format!("{segment}/rlog.zst"));
        assert_eq!(*bytes, segment.rsplit_once("--").unwrap().1.as_bytes());
    }
    assert_eq!(members[3].0, "manifest.json");
    let mut expected = plan;
    expected["omittedWhileStreaming"] = json!([]);
    assert_eq!(
        serde_json::from_slice::<Value>(members[3].1).unwrap(),
        expected
    );
}

#[tokio::test]
async fn preview_reports_gaps_and_lock_scope_and_preserves_single_downloads() {
    let temp = tempfile::tempdir().unwrap();
    let root = temp.path().join("realdata");
    add(
        &root,
        "route-a--0",
        "13:22:00",
        &[
            ("fcamera.hevc", b"original"),
            ("fcamera.mp4", b"copy"),
            ("ecamera.hevc", b"wide"),
            ("rlog.bz2", b"log"),
            ("qcamera.ts", b"video"),
            ("qlog.zst", b"quick"),
            ("unrelated.lock", b""),
        ],
    );
    add(
        &root,
        "route-a--1",
        "13:23:01",
        &[("fcamera.hevc", b"active"), ("rlog.lock", b"")],
    );
    add(
        &root,
        "route-a--2",
        "13:24:02",
        &[
            ("fcamera.hevc", b"active"),
            ("fcamera.hevc.lock", b""),
            ("fcamera.ts", b"fallback"),
            ("ecamera.hevc", b"active"),
            ("ecamera.lock", b""),
            ("ecamera.ts", b"also active"),
        ],
    );
    add(
        &root,
        "route-b--0",
        "13:25:00",
        &[("ecamera.hevc", b"wide")],
    );
    add(&root, "route-b--1", "13:26:00", &[("rlog.zst", b"")]);
    symlink(root.join("route-a--0"), root.join("alias--0")).unwrap();
    symlink(
        root.join("route-a--0/rlog.bz2"),
        root.join("route-b--0/rlog.zst"),
    )
    .unwrap();

    let server = Server::start(temp.path()).await;
    let query = "start=2026-12-11T13:21:00&end=2026-12-11T13:25:00&kind=road&kind=wide&kind=rlog";
    let plan = payload(
        server
            .get(&format!("download-preview?{query}"))
            .send()
            .await
            .unwrap(),
    )
    .await;
    let segments = plan["segments"].as_array().unwrap();
    assert_eq!(segments.len(), 4);
    assert_eq!(
        segments[0]["files"],
        json!({"road":"fcamera.hevc", "wide":"ecamera.hevc", "rlog":"rlog.bz2"})
    );
    assert_eq!(segments[1]["files"], json!({}));
    assert_eq!(segments[1]["missing"], json!(["road", "wide", "rlog"]));
    assert_eq!(segments[2]["files"], json!({"road":"fcamera.ts"}));
    assert_eq!(segments[3]["files"], json!({"wide":"ecamera.hevc"}));
    assert_eq!(plan["missing"], json!({"road":2,"wide":2,"rlog":3}));
    assert_eq!(
        plan["gaps"],
        json!([{"startEpoch":epoch("13:22:00"),"endEpoch":epoch("13:23:02")}])
    );
    assert_eq!(plan["untimedCount"], 1);

    for (kind, expected) in [
        ("qcamera", "video"),
        ("qlog", "quick"),
        ("rlog", "log"),
        ("road", "original"),
    ] {
        let response = server
            .get(&format!("download/route-a--0/{kind}"))
            .send()
            .await
            .unwrap();
        assert_eq!(response.status(), StatusCode::OK);
        assert_eq!(response.bytes().await.unwrap(), expected);
    }
    // Nothing recorded while RecordFront is off.
    let driver = "download/route-a--0/driver";
    let missing = server.get(driver).send().await.unwrap();
    assert_eq!(missing.status(), StatusCode::NOT_FOUND);
    fs::write(root.join("route-a--0/dcamera.hevc"), b"driver").unwrap();
    let response = server.get(driver).send().await.unwrap();
    assert_eq!(response.status(), StatusCode::OK);
    assert_eq!(response.bytes().await.unwrap(), "driver");
    let partial = server
        .get("download/route-a--0/road")
        .header("range", "bytes=1-3")
        .send()
        .await
        .unwrap();
    assert_eq!(partial.status(), StatusCode::PARTIAL_CONTENT);
    assert_eq!(partial.headers()["content-range"], "bytes 1-3/8");
    let etag = partial.headers()["etag"].clone();
    assert_eq!(partial.bytes().await.unwrap(), "rig");
    let head = server
        .client
        .head(format!("{}/download/route-a--0/road", server.url))
        .send()
        .await
        .unwrap();
    assert_eq!(head.status(), StatusCode::OK);
    assert_eq!(head.headers()["content-length"], "8");
    assert!(head.bytes().await.unwrap().is_empty());
    assert_eq!(
        server
            .get("download/route-a--0/road")
            .header("if-none-match", etag)
            .send()
            .await
            .unwrap()
            .status(),
        StatusCode::NOT_MODIFIED
    );

    for path in [
        "download/route-a--1/road",
        "download/route-a--2/wide",
        "download/alias--0/road",
        "download/route-b--0/rlog",
        "download/route-b--1/rlog",
    ] {
        assert_eq!(
            server.get(path).send().await.unwrap().status(),
            StatusCode::NOT_FOUND
        );
    }
    assert_eq!(
        server
            .get("download/bad%2Fpath--0/road")
            .send()
            .await
            .unwrap()
            .status(),
        StatusCode::BAD_REQUEST
    );
    for query in [
        SAMPLE.to_owned(),
        format!("{SAMPLE}&kind=qlog"),
        format!("{SAMPLE}&kind=road&start=2026-12-11T13:21"),
        format!("{SAMPLE}&kind=road&end=invalid"),
        format!("{}&kind=road", SAMPLE.replace("2026-12-11", "2026-02-29")),
        format!("{}&kind=rlog", SAMPLE.replace("13:22", "13:25")),
        format!("{SAMPLE}&kind=road&kind=../rlog"),
        format!("{}&kind=rlog", SAMPLE.replace("13:24", "13:22")),
        format!("{}&kind=rlog", SAMPLE.replace("13:22", "13:22:60")),
    ] {
        assert_eq!(
            server
                .get(&format!("download-preview?{query}"))
                .send()
                .await
                .unwrap()
                .status(),
            StatusCode::BAD_REQUEST
        );
    }
    let empty = "start=2026-12-11T13:25:00&end=2026-12-11T13:26:00&kind=rlog";
    assert_eq!(
        payload(
            server
                .get(&format!("download-preview?{empty}"))
                .send()
                .await
                .unwrap()
        )
        .await["fileCount"],
        0
    );
    assert_eq!(
        server
            .get(&format!("download-range?{empty}"))
            .send()
            .await
            .unwrap()
            .status(),
        StatusCode::NOT_FOUND
    );
    assert_eq!(
        server
            .client
            .head(format!("{}/download-range?{query}", server.url))
            .send()
            .await
            .unwrap()
            .status(),
        StatusCode::METHOD_NOT_ALLOWED
    );
}

#[tokio::test]
async fn archive_records_files_locked_or_replaced_after_planning() {
    let temp = tempfile::tempdir().unwrap();
    let root = temp.path().join("realdata");
    add(
        &root,
        "route-a--0",
        "13:23:00",
        &[
            ("fcamera.hevc", b"road"),
            ("ecamera.hevc", b"wide"),
            ("rlog.zst", b"log"),
        ],
    );
    let service = Service::for_test(root.clone(), temp.path().join("read.json"), None, None);
    let query = Query::parse(&format!("{SAMPLE}&kind=road&kind=wide&kind=rlog")).unwrap();
    let plan = Plan::build(&service, query).unwrap();
    assert_eq!(plan.file_count, 3);
    let folder = root.join("route-a--0");
    fs::write(folder.join("fcamera.lock"), b"").unwrap();
    fs::remove_file(folder.join("ecamera.hevc")).unwrap();
    symlink(folder.join("rlog.zst"), folder.join("ecamera.hevc")).unwrap();
    let bytes = download_stream::archive(root, plan)
        .collect()
        .await
        .unwrap()
        .to_bytes();
    let members = tar_members(&bytes);
    assert_eq!(members[0], ("route-a--0/rlog.zst", b"log".as_slice()));
    assert_eq!(members.len(), 2);
    let manifest: Value = serde_json::from_slice(members[1].1).unwrap();
    assert_eq!(manifest["bytes"], 3);
    assert_eq!(manifest["fileCount"], 1);
    assert_eq!(manifest["missing"], json!({"road":1,"wide":1,"rlog":0}));
    assert_eq!(
        manifest["omittedWhileStreaming"],
        json!([
            {"segment":"route-a--0","kind":"road","file":"fcamera.hevc"},
            {"segment":"route-a--0","kind":"wide","file":"ecamera.hevc"}
        ])
    );
}

#[tokio::test]
async fn recording_ranges_are_bounded_and_resumes_check_the_etag() {
    let temp = tempfile::tempdir().unwrap();
    let root = temp.path().join("realdata");
    add(
        &root,
        "route--0",
        "13:22:00",
        &[("fcamera.hevc", b"12345678")],
    );
    let server = Server::start(temp.path()).await;
    let url = "download/route--0/road";
    for range in [
        "bytes=-0",
        "bytes=-00",
        "bytes=8-",
        "bytes=7-6",
        "bytes=0-1,2-3",
        "bytes=999999999999999999999999-",
    ] {
        let response = server.get(url).header("range", range).send().await.unwrap();
        assert_eq!(
            response.status(),
            StatusCode::RANGE_NOT_SATISFIABLE,
            "{range}"
        );
        assert_eq!(response.headers()["content-range"], "bytes */8");
        assert!(response.bytes().await.unwrap().is_empty());
    }
    let response = server
        .get(url)
        .header("range", "bytes=-2")
        .send()
        .await
        .unwrap();
    assert_eq!(response.status(), StatusCode::PARTIAL_CONTENT);
    let etag = response.headers()["etag"].clone();
    assert_eq!(response.bytes().await.unwrap(), "78");
    let response = server
        .get(url)
        .header("range", "bytes=6-999")
        .header("if-range", etag)
        .send()
        .await
        .unwrap();
    assert_eq!(response.headers()["content-range"], "bytes 6-7/8");
    assert_eq!(response.bytes().await.unwrap(), "78");
    let response = server
        .get(url)
        .header("range", "bytes=6-")
        .header("if-range", r#""stale""#)
        .send()
        .await
        .unwrap();
    assert_eq!(response.status(), StatusCode::OK);
    assert_eq!(response.bytes().await.unwrap(), "12345678");
}

#[tokio::test]
async fn invalid_source_epochs_fall_through_to_a_timed_recording() {
    let temp = tempfile::tempdir().unwrap();
    let root = temp.path().join("realdata");
    add(
        &root,
        "route--0",
        "13:23:00",
        &[("qcamera.ts", b"clip"), ("rlog", b"log")],
    );
    File::open(root.join("route--0/qcamera.ts"))
        .unwrap()
        .set_times(FileTimes::new().set_modified(UNIX_EPOCH))
        .unwrap();
    let server = Server::start(temp.path()).await;
    let plan = payload(
        server
            .get(&format!("download-preview?{SAMPLE}&kind=rlog"))
            .send()
            .await
            .unwrap(),
    )
    .await;
    assert_eq!(plan["fileCount"], 1);
    assert_eq!(plan["segments"][0]["endEpoch"], epoch("13:23:00"));
}

#[tokio::test]
async fn interrupted_stream_releases_the_open_recording_and_detects_truncation() {
    let temp = tempfile::tempdir().unwrap();
    let root = temp.path().join("realdata");
    add(&root, "route--0", "13:23:00", &[("rlog", b"log")]);
    let path = root.join("route--0/rlog");
    let service = Service::for_test(root.clone(), temp.path().join("read.json"), None, None);
    let query = Query::parse(&format!("{SAMPLE}&kind=rlog")).unwrap();
    let plan = Plan::build(&service, query).unwrap();
    File::options()
        .write(true)
        .open(&path)
        .unwrap()
        .set_len(8 * 1024 * 1024)
        .unwrap();
    let mut body = download_stream::archive(root, plan);
    let header = body.frame().await.unwrap().unwrap().into_data().unwrap();
    assert_eq!(header.len(), 512);
    drop(body);
    let is_open = || {
        fs::read_dir("/proc/self/fd")
            .unwrap()
            .flatten()
            .any(|fd| fs::read_link(fd.path()).is_ok_and(|target| target == path))
    };
    tokio::time::timeout(Duration::from_secs(2), async {
        while is_open() {
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
    })
    .await
    .unwrap();
    let file = tokio::fs::File::open(&path).await.unwrap();
    fs::write(path, b"short").unwrap();
    let result = download_stream::recording(file, 100).collect().await;
    assert!(matches!(result, Err(error) if error.kind() == std::io::ErrorKind::UnexpectedEof));
}

#[test]
fn locked_camera_does_not_cache_an_in_progress_timestamp() {
    let temp = tempfile::tempdir().unwrap();
    let root = temp.path().join("realdata");
    add(
        &root,
        "route--0",
        "13:21:00",
        &[("fcamera.hevc", b"video"), ("fcamera.lock", b"")],
    );
    let service = Service::for_test(root.clone(), temp.path().join("read.json"), None, None);
    let build = || {
        Plan::build(
            &service,
            Query::parse(&format!("{SAMPLE}&kind=road")).unwrap(),
        )
        .unwrap()
    };
    assert_eq!(build().file_count, 0);
    let end = UNIX_EPOCH + Duration::from_secs(epoch("13:23:00") as u64);
    File::open(root.join("route--0/fcamera.hevc"))
        .unwrap()
        .set_times(FileTimes::new().set_modified(end))
        .unwrap();
    fs::remove_file(root.join("route--0/fcamera.lock")).unwrap();
    assert_eq!(build().file_count, 1);
}

#[test]
fn boundaries_carry_the_browser_offset_and_default_to_kst() {
    use super::download_range::Query;
    let kst = Query::parse("start=2026-12-11T13:22&end=2026-12-11T13:24:30&kind=rlog").unwrap();
    assert_eq!(
        (kst.requested.start_epoch, kst.requested.end_epoch),
        (epoch("13:22:00"), epoch("13:24:30"))
    );
    assert_eq!(
        kst.filename,
        "carrot-20261211-132200_20261211-132430-KST.tar"
    );
    // The same wall times in New York (UTC-5) are 14 hours later.
    let ny = Query::parse("start=2026-12-11T13:22-05:00&end=2026-12-11T13:24:30%2D05:00&kind=road")
        .unwrap();
    assert_eq!(ny.requested.start_epoch, epoch("13:22:00") + 14 * 3600);
    assert_eq!(
        ny.filename,
        "carrot-20261211-132200_20261211-132430-UTC-0500.tar"
    );
    // `%2B09:00` and an unescaped `+` (a space after decoding) both mean +09:00.
    for raw in [
        "start=2026-12-11T13:22%2B09:00&end=2026-12-11T13:24+09:00&kind=rlog",
        "start=2026-12-11T13:22:00%2B09:00&end=2026-12-11T13:24:00%2B09:00&kind=rlog",
    ] {
        let query = Query::parse(raw).unwrap();
        assert_eq!(query.requested.start_epoch, epoch("13:22:00"), "{raw}");
        assert!(query.filename.ends_with("-KST.tar"));
    }
    // A DST change: the end is earlier than the start once both offsets apply.
    assert!(
        Query::parse("start=2026-11-01T01:50-04:00&end=2026-11-01T01:10-05:00&kind=rlog").is_ok()
    );
    assert!(
        Query::parse("start=2026-11-01T01:50-04:00&end=2026-11-01T00:40-05:00&kind=rlog").is_err()
    );
    for bad in ["+9:00", "+15:00", "+09:60", "*09:00", "+09-00"] {
        let raw = format!(
            "start=2026-12-11T13:22{}&end=2026-12-11T13:24&kind=rlog",
            bad.replace('+', "%2B")
        );
        assert!(Query::parse(&raw).is_err(), "{bad}");
    }
}
