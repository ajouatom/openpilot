//! carrot/server/tests/test_dashcam_downloads.py, plus what only a stream can get wrong.
use super::super::MetadataFiles;
use super::*;
use http_body_util::BodyExt;
use std::time::{Duration, UNIX_EPOCH};

struct Recordings {
    directory: tempfile::TempDir,
    service: Arc<Service>,
    files: Arc<MetadataFiles>,
}

fn epoch(local: &str) -> i64 {
    boundary(local).unwrap().timestamp()
}

fn set_time(path: &Path, end: i64) {
    let time = UNIX_EPOCH + Duration::from_secs(u64::try_from(end).unwrap());
    File::options()
        .append(true)
        .open(path)
        .unwrap()
        .set_modified(time)
        .unwrap();
}

fn segment(name: &str) -> Value {
    Value::text(name)
}

fn json(bytes: &[u8]) -> serde_json::Value {
    serde_json::from_slice(bytes).unwrap()
}

impl Recordings {
    fn new() -> Self {
        let directory = tempfile::tempdir().unwrap();
        let root = directory.path().join("realdata");
        fs::create_dir(&root).unwrap();
        let state = directory.path().join("state.json");
        let service = Service::for_test(root, state, None, None);
        Self {
            files: MetadataFiles::for_test(Arc::clone(&service), Vec::new()),
            directory,
            service,
        }
    }

    fn add(&self, name: &str, end: &str, files: &[(&str, &[u8])]) -> PathBuf {
        let folder = self.service.root.join(name);
        fs::create_dir(&folder).unwrap();
        for (file, data) in files {
            fs::write(folder.join(file), data).unwrap();
            // a lock is as new as the drive it belongs to
            if !file.ends_with(".lock") {
                set_time(&folder.join(file), epoch(end));
            }
        }
        folder
    }

    async fn send(&self, method: Method, uri: &str, headers: &[(&str, &str)]) -> Response<Body> {
        let mut request = Request::builder().method(method).uri(uri);
        for (name, value) in headers {
            request = request.header(*name, *value);
        }
        let request = request.body(()).unwrap();
        if matches(request.uri().path()) {
            return handle(request, Arc::clone(&self.service)).await;
        }
        super::super::metadata_handle(request, Arc::clone(&self.files)).await
    }

    async fn get(&self, uri: &str) -> Response<Body> {
        self.send(Method::GET, uri, &[]).await
    }

    fn plan(&self, start: i64, end: i64, kinds: &[&'static str]) -> (Plan, Vec<Member>) {
        let time = |epoch| {
            chrono::DateTime::from_timestamp(epoch, 0)
                .unwrap()
                .fixed_offset()
        };
        let query = Query {
            start: time(start),
            end: time(end),
            kinds: kinds.to_vec(),
        };
        range_plan(&self.service, &query).unwrap()
    }
}

async fn body(response: Response<Body>) -> Vec<u8> {
    let collected = response.into_body().collect().await.unwrap();
    collected.to_bytes().to_vec()
}

fn header_of(response: &Response<Body>, name: header::HeaderName) -> &str {
    response.headers()[name].to_str().unwrap()
}

fn chosen(members: &[Member]) -> Vec<(String, &'static str)> {
    members
        .iter()
        .map(|member| (file_name(&member.path), member.kind))
        .collect()
}

fn names(plan: &Plan) -> Vec<&str> {
    plan.segments
        .iter()
        .map(|item| item.segment.as_str())
        .collect()
}

fn span(start_epoch: i64, end_epoch: i64) -> Span {
    Span {
        start_epoch,
        end_epoch,
    }
}

/// A small independent reader: names and contents of the archive's files.
fn untar(archive: &[u8]) -> Vec<(String, Vec<u8>)> {
    assert_eq!(archive.len() % BLOCK, 0);
    let text = |bytes: &[u8]| {
        let end = bytes.iter().position(|byte| *byte == 0);
        String::from_utf8(bytes[..end.unwrap_or(bytes.len())].to_vec()).unwrap()
    };
    let mut files = Vec::new();
    let mut offset = 0;
    while archive[offset] != 0 {
        let head = &archive[offset..offset + BLOCK];
        let sum = head.iter().map(|byte| u32::from(*byte)).sum::<u32>()
            - head[148..156].iter().map(|b| u32::from(*b)).sum::<u32>()
            + 8 * 32;
        assert_eq!(u32::from_str_radix(&text(&head[148..155]), 8), Ok(sum));
        let size = usize::from_str_radix(&text(&head[124..136]), 8).unwrap();
        let prefix = text(&head[345..500]);
        let name = text(&head[..100]);
        let start = offset + BLOCK;
        files.push((
            if prefix.is_empty() {
                name
            } else {
                format!("{prefix}/{name}")
            },
            archive[start..start + size].to_vec(),
        ));
        offset = start + size.next_multiple_of(BLOCK);
    }
    assert_eq!(archive[offset..], [0; 2 * BLOCK]);
    files
}

#[tokio::test]
async fn range_download_matches_log_only_segments_at_both_edges() {
    let recordings = Recordings::new();
    let route = "00000496--3b77d7a29c";
    for (index, minute) in (82..87).zip(21..) {
        recordings.add(
            &format!("{route}--{index}"),
            &format!("2026-12-11T13:{minute}:13"),
            &[("rlog.zst", index.to_string().as_bytes())],
        );
    }
    let query = "start=2026-12-11T13:22&end=2026-12-11T13:24&kind=road&kind=wide&kind=rlog";
    let response = recordings
        .get(&format!("/api/dashcam/download-preview?{query}"))
        .await;
    assert_eq!(response.status(), 200);
    assert_eq!(header_of(&response, header::CACHE_CONTROL), "no-store");
    let mut plan = json(&body(response).await);
    let folders = [83, 84, 85].map(|index| format!("{route}--{index}"));
    let listed = plan["segments"].as_array().unwrap();
    assert!(listed
        .iter()
        .map(|item| item["segment"].as_str().unwrap())
        .eq(&folders));
    let (first, last) = (epoch("2026-12-11T13:21:13"), epoch("2026-12-11T13:24:13"));
    assert_eq!(
        plan["included"],
        serde_json::json!([{"startEpoch": first, "endEpoch": last}])
    );
    assert_eq!(plan["gaps"], serde_json::json!([]));
    assert_eq!(
        plan["missing"],
        serde_json::json!({"road": 3, "wide": 3, "rlog": 0})
    );
    assert_eq!(plan["fileCount"], 3);

    let response = recordings
        .get(&format!("/api/dashcam/download-range?{query}"))
        .await;
    assert_eq!(response.status(), 200);
    assert_eq!(
        header_of(&response, header::CONTENT_TYPE),
        "application/x-tar"
    );
    assert_eq!(
        header_of(&response, header::CONTENT_DISPOSITION),
        "attachment; filename=\"carrot-20261211-132200_20261211-132400-KST.tar\""
    );
    let mut files = untar(&body(response).await);
    let (name, manifest) = files.pop().unwrap();
    plan["omittedWhileStreaming"] = serde_json::json!([]);
    assert_eq!((name.as_str(), json(&manifest)), ("manifest.json", plan));
    let expected =
        [83, 84, 85].map(|i| (format!("{route}--{i}/rlog.zst"), i.to_string().into_bytes()));
    assert_eq!(files, expected);
}

#[test]
fn preview_selects_originals_across_routes_and_reports_gaps() {
    let recordings = Recordings::new();
    recordings.add(
        "route-a--0",
        "2026-12-12T00:00:00",
        &[
            ("fcamera.hevc", b"original"),
            ("fcamera.mp4", b"copy"),
            ("ecamera.hevc", b"wide"),
            ("rlog.bz2", b"rlog"),
        ],
    );
    recordings.add(
        "route-a--1",
        "2026-12-12T00:01:00",
        &[("fcamera.hevc", b"writing"), ("rlog.lock", b"")],
    );
    recordings.add(
        "route-b--0",
        "2026-12-12T00:02:00",
        &[("ecamera.hevc", b"wide")],
    );
    let (start, end) = (epoch("2026-12-11T23:59:30"), epoch("2026-12-12T00:01:30"));
    let (plan, members) = recordings.plan(start, end, &RANGE_KINDS);
    assert_eq!(names(&plan), ["route-a--0", "route-a--1", "route-b--0"]);
    assert_eq!(
        chosen(&members),
        [
            ("fcamera.hevc".into(), "road"),
            ("ecamera.hevc".into(), "wide"),
            ("rlog.bz2".into(), "rlog"),
            ("ecamera.hevc".into(), "wide"),
        ]
    );
    assert_eq!(plan.missing.0, [("road", 2), ("wide", 1), ("rlog", 2)]);
    let boundary = epoch("2026-12-12T00:01:00");
    assert_eq!(plan.gaps, [span(epoch("2026-12-12T00:00:00"), boundary)]);
    let (edge, _) = recordings.plan(boundary, end, &["wide"]);
    assert_eq!(names(&edge), ["route-b--0"]);
}

#[test]
fn adjacent_indices_leave_a_gap_when_recording_times_are_over_a_minute_apart() {
    for delta in [61, 90, 120] {
        let recordings = Recordings::new();
        let end = epoch("2026-12-11T13:22:00");
        recordings.add(
            "route-a--0",
            "2026-12-11T13:22:00",
            &[("qcamera.ts", b"video")],
        );
        let next = recordings.add("route-a--1", "2026-12-11T13:22:00", &[("rlog.zst", b"log")]);
        set_time(&next.join("rlog.zst"), end + delta);
        let gap_end = end + delta - 60;
        let (plan, members) = recordings.plan(end, gap_end, &["rlog"]);
        assert!(members.is_empty() && plan.segments.is_empty());
        assert_eq!(plan.gaps, [span(end, gap_end)]);
        let times = recordings
            .service
            .catalog
            .segment_times(&[segment("route-a--1")], &segment("route-a--0"))
            .unwrap();
        assert_eq!((times[0].1, times[0].2), (gap_end, end + delta));
    }
}

#[test]
fn route_times_use_mixed_sources_and_keep_equal_mtimes_downloadable() {
    let recordings = Recordings::new();
    recordings.add("route-a--0", "2026-12-11T13:20:00", &[]);
    let first = recordings.add(
        "route-a--1",
        "2026-12-11T13:22:00",
        &[
            ("qcamera.ts", b"video"),
            ("qcamera.mp4", b"converted"),
            ("rlog.zst", b"log"),
        ],
    );
    recordings.add("route-a--2", "2026-12-11T13:22:00", &[("rlog.bz2", b"log")]);
    recordings.add(
        "route-a--3",
        "2026-12-11T13:23:00",
        &[("ecamera.hevc", b"video")],
    );
    recordings.add("route-a--4", "2026-12-11T13:24:00", &[("qcamera.ts", b"")]);
    for name in ["qcamera.mp4", "rlog.zst"] {
        set_time(&first.join(name), epoch("2026-12-11T13:25:00"));
    }
    let catalog = &recordings.service.catalog;
    let segments = [0, 1, 2, 3, 4].map(|index| segment(&format!("route-a--{index}")));
    let at = |minute: i64| epoch("2026-12-11T13:00:00") + minute * 60;
    let times = catalog.segment_times(&segments, &Value::Null).unwrap();
    let times = times
        .into_iter()
        .map(|(name, start, end)| (Value::Text(name).string().unwrap(), start, end));
    assert_eq!(
        times.collect::<Vec<_>>(),
        [
            ("route-a--1".into(), at(21), at(22)),
            ("route-a--2".into(), at(21), at(22)),
            ("route-a--3".into(), at(22), at(23)),
        ]
    );
    assert_eq!(
        catalog.route_time_bounds(&segments).unwrap(),
        (at(21), at(23))
    );
    let ends = [segments[0].clone(), segments[4].clone()];
    assert_eq!(catalog.route_time_bounds(&ends).unwrap(), (0, 0));

    // loggerd's note, also one that arrives after the first look, goes before the file times.
    let note = |value: String| {
        rustix::fs::setxattr(
            &first,
            "user.carrot.clock",
            value.as_bytes(),
            rustix::fs::XattrFlags::empty(),
        )
        .unwrap();
    };
    let (start, end) = (epoch("2027-01-01T08:00:00"), epoch("2027-01-01T08:01:00"));
    note(format!("{start} {end}"));
    let noted = catalog
        .segment_times(&segments[1..2], &Value::Null)
        .unwrap();
    assert_eq!((noted[0].1, noted[0].2), (start, end));
    assert_eq!(
        catalog.route_time_bounds(&segments[1..2]).unwrap(),
        (start, end)
    );
    // A note that makes no sense is ignored.
    note(format!("{end} {start}"));
    assert_eq!(
        catalog.route_time_bounds(&segments[1..2]).unwrap(),
        (at(21), at(22))
    );
}

#[tokio::test]
async fn single_download_preserves_head_and_ranges_and_respects_relevant_locks() {
    let recordings = Recordings::new();
    let folder = recordings.add(
        "route-a--0",
        "2026-12-11T13:23:00",
        &[
            ("qcamera.ts", b"video"),
            ("qcamera.mp4", b"converted"),
            ("qlog.zst", b"quick"),
            ("rlog.zst", b"full"),
            ("upload.lock", b""),
        ],
    );
    let url = |kind: &str| format!("/api/dashcam/download/route-a--0/{kind}");
    for (kind, name, data) in [
        ("qcamera", "qcamera.ts", b"video".as_slice()),
        ("qlog", "qlog.zst", b"quick"),
        ("rlog", "rlog.zst", b"full"),
    ] {
        let response = recordings.get(&url(kind)).await;
        assert_eq!(response.status(), 200);
        assert_eq!(
            header_of(&response, header::CONTENT_DISPOSITION),
            format!("attachment; filename=\"route-a--0--{name}\"")
        );
        assert_eq!(body(response).await, data);
        let response = recordings.send(Method::HEAD, &url(kind), &[]).await;
        assert_eq!(response.status(), 200);
        assert_eq!(
            header_of(&response, header::CONTENT_LENGTH),
            data.len().to_string()
        );
        assert!(body(response).await.is_empty());
        let range = [("range", "bytes=1-2")];
        let response = recordings.send(Method::GET, &url(kind), &range).await;
        assert_eq!(response.status(), 206);
        assert_eq!(body(response).await, data[1..3]);
    }
    let status = async |kind: &str| recordings.get(&url(kind)).await.status().as_u16();
    fs::write(folder.join("qcamera.ts.lock"), "").unwrap();
    fs::write(folder.join("qlog.lock"), "").unwrap();
    assert_eq!(
        body(recordings.get(&url("qcamera")).await).await,
        b"converted"
    );
    assert_eq!((status("qlog").await, status("rlog").await), (404, 200));
    fs::write(folder.join("rlog.lock"), "").unwrap();
    for kind in ["qcamera", "qlog", "rlog"] {
        assert_eq!(status(kind).await, 404);
    }
    fs::remove_file(folder.join("rlog.lock")).unwrap();
    assert_eq!(status("rlog").await, 200);

    // This branch's own camera names, next to the original's.
    for (own, original, name) in [
        ("fcamera", "road", "fcamera.hevc"),
        ("ecamera", "wide", "ecamera.hevc"),
        ("dcamera", "driver", "dcamera.hevc"),
    ] {
        assert_eq!(status(own).await, 404); // nothing recorded
        fs::write(folder.join(name), name).unwrap();
        for kind in [own, original] {
            let response = recordings.get(&url(kind)).await;
            assert_eq!(
                header_of(&response, header::CONTENT_DISPOSITION),
                format!("attachment; filename=\"route-a--0--{name}\"")
            );
            assert_eq!(body(response).await, name.as_bytes());
        }
    }
}

#[tokio::test]
async fn range_rejects_bad_inputs_and_reports_empty_selection() {
    let recordings = Recordings::new();
    let folder = recordings.add(
        "route--0",
        "2026-12-11T13:23:00",
        &[("qcamera.ts", b"video"), ("rlog", b"log")],
    );
    set_time(&folder.join("qcamera.ts"), 0); // an invalid time: the log's is used
    let valid = "start=2026-12-11T13:22&end=2026-12-11T13:24";
    let log = format!("{valid}&kind=rlog");
    for query in [
        String::new(),
        valid.into(),
        format!("{valid}&kind=../../rlog"),
        format!("{valid}&kind=qlog"),
        log.replace("13:24", "13:22"),
        log.replace("13:22", "13:25"),
        log.replace("13:22", "13:22:60"),
        log.replace("12-11", "02-29"),
        log.replace("start=2026", "start=0000"),
        log.replace("start=2026-12-11T13:22", "start=2026-12-11T1%E2%82%AC"),
        format!("{log}&start=invalid"),
        format!("{log}&end=2026-12-11T13:25"),
    ] {
        for endpoint in [PREVIEW, RANGE] {
            let response = recordings.get(&format!("{endpoint}?{query}")).await;
            assert_eq!(response.status(), 400, "{query}");
        }
    }
    let count = async |query: &str| {
        let response = recordings.get(&format!("{PREVIEW}?{query}")).await;
        json(&body(response).await)["fileCount"].as_u64()
    };
    assert_eq!(count(&log).await, Some(1));
    let road = format!("{valid}&kind=road");
    assert_eq!(count(&road).await, Some(0));
    let empty = recordings.get(&format!("{RANGE}?{road}")).await;
    assert_eq!(empty.status(), 404);
    let early = log.replace("start=2026-12-11T13:22", "start=0001-01-01T00:00");
    let early = recordings.get(&format!("{RANGE}?{early}")).await;
    assert!(header_of(&early, header::CONTENT_DISPOSITION).contains("carrot-00010101-000000_"));
    assert_eq!(untar(&body(early).await).len(), 2);

    let uri = format!("{RANGE}?{log}");
    let head = recordings.send(Method::HEAD, &uri, &[]).await;
    assert_eq!(head.status(), 405);
    for path in [
        "bad%2Fpath--1",
        "..",
        "%2e%2e%2froute--0",
        "route--0%00",
        "route",
    ] {
        let response = recordings
            .get(&format!("/api/dashcam/download/{path}/rlog"))
            .await;
        assert_eq!(response.status(), 400, "{path}");
    }
}

#[tokio::test]
async fn downloads_ignore_symlinks_also_when_they_appear_after_the_selection() {
    let recordings = Recordings::new();
    let folder = recordings.add(
        "route-a--0",
        "2026-12-11T13:23:00",
        &[("rlog.zst", b"legitimate"), ("ecamera.hevc", b"wide")],
    );
    let outside = recordings.directory.path().join("outside");
    fs::write(&outside, "outside root").unwrap();
    let link = |target: &Path, path: PathBuf| std::os::unix::fs::symlink(target, path).unwrap();
    link(&outside, folder.join("fcamera.hevc"));
    link(&folder, folder.with_file_name("alias--0"));
    let (start, end) = (epoch("2026-12-11T13:22"), epoch("2026-12-11T13:24"));
    let (plan, members) = recordings.plan(start, end, &RANGE_KINDS);
    assert_eq!(
        chosen(&members),
        [("ecamera.hevc".into(), "wide"), ("rlog.zst".into(), "rlog")]
    );
    assert_eq!(plan.missing.0, [("road", 1), ("wide", 0), ("rlog", 0)]);
    for (name, kind) in [("alias--0", "rlog"), ("route-a--0", "road")] {
        let uri = format!("/api/dashcam/download/{name}/{kind}");
        assert_eq!(recordings.get(&uri).await.status(), 404);
    }
    assert!(open_recording(&folder.join("fcamera.hevc")).is_err());
    assert!(open_recording(&folder.with_file_name("alias--0").join("rlog.zst")).is_err());
    // selected, then replaced or locked
    fs::remove_file(folder.join("ecamera.hevc")).unwrap();
    link(&outside, folder.join("ecamera.hevc"));
    assert!(open_recording(&members[0].path).is_err());
    assert!(open_recording(&members[1].path).is_ok());
    fs::write(folder.join("rlog.zst.lock"), "").unwrap();
    assert!(open_recording(&members[1].path).is_err());
}

#[tokio::test]
async fn single_download_uses_the_recording_and_checks_byte_ranges() {
    let recordings = Recordings::new();
    recordings.add(
        "route--0",
        "2026-12-11T13:23:00",
        &[("fcamera.hevc", b"12345678"), ("fcamera.hevc.gz", b"other")],
    );
    let uri = "/api/dashcam/download/route--0/road";
    let send = |headers: Vec<(&'static str, String)>| {
        let recordings = &recordings;
        async move {
            let headers = headers.iter().map(|(name, value)| (*name, value.as_str()));
            let headers = headers.collect::<Vec<_>>();
            recordings.send(Method::GET, uri, &headers).await
        }
    };
    let original = send(vec![("accept-encoding", "gzip".into())]).await;
    assert!(!original.headers().contains_key(header::CONTENT_ENCODING));
    let etag = header_of(&original, header::ETAG).to_owned();
    let modified = header_of(&original, header::LAST_MODIFIED).to_owned();
    assert_eq!(body(original).await, b"12345678");
    for invalid in [
        "bytes=-0",
        "bytes=-00",
        "bytes=8-",
        "bytes=7-6",
        "bytes=0-1,2-3",
        "bytes=999999999999999999999999-",
    ] {
        let response = send(vec![("range", invalid.into())]).await;
        assert_eq!(response.status(), 416, "{invalid}");
        assert_eq!(header_of(&response, header::CONTENT_RANGE), "bytes */8");
        assert!(body(response).await.is_empty());
    }
    for range in ["bytes=-2", "bytes=6-999", "bytes=6-"] {
        let partial = send(vec![("range", range.into()), ("if-range", etag.clone())]).await;
        assert_eq!(partial.status(), 206);
        assert_eq!(header_of(&partial, header::CONTENT_RANGE), "bytes 6-7/8");
        assert_eq!(body(partial).await, b"78");
    }
    let stale = vec![
        ("range", "bytes=6-".into()),
        ("if-range", "\"stale\"".into()),
    ];
    let stale = send(stale).await;
    assert_eq!(stale.status(), 200);
    assert_eq!(body(stale).await, b"12345678");
    for (name, value, status) in [
        ("if-none-match", etag, 304),
        ("if-match", "\"stale\"".into(), 412),
        ("if-modified-since", modified, 304),
    ] {
        assert_eq!(send(vec![(name, value)]).await.status(), status);
    }
}

#[test]
fn a_camera_lock_never_caches_the_in_progress_timestamp() {
    let recordings = Recordings::new();
    let folder = recordings.add(
        "route--0",
        "2026-12-11T13:21:00",
        &[("fcamera.hevc", b"video"), ("fcamera.lock", b"")],
    );
    let (start, end) = (epoch("2026-12-11T13:22:00"), epoch("2026-12-11T13:23:00"));
    assert!(recordings.plan(start, end, &["road"]).1.is_empty());
    set_time(&folder.join("fcamera.hevc"), end);
    fs::remove_file(folder.join("fcamera.lock")).unwrap();
    let (_, members) = recordings.plan(start, end, &["road"]);
    assert_eq!(chosen(&members), [("fcamera.hevc".into(), "road")]);
}

#[tokio::test]
async fn a_lock_left_behind_by_a_power_cut_does_not_keep_the_segment() {
    let now = std::time::SystemTime::now().duration_since(UNIX_EPOCH);
    let now = i64::try_from(now.unwrap().as_secs()).unwrap();
    let recordings = Recordings::new();
    let locks = ["rlog.lock", "fcamera.hevc.lock"];
    let folder = recordings.add(
        "route--0",
        "2026-12-11T13:23:00",
        &[
            ("fcamera.hevc", b"road"),
            ("rlog.zst", b"log"),
            (locks[0], b""),
            (locks[1], b""),
        ],
    );
    // (preview count, TAR status, single fcamera status, single rlog status)
    let served = async || {
        let query = "start=2026-12-11T13:22&end=2026-12-11T13:24&kind=road&kind=rlog";
        let plan = recordings.get(&format!("{PREVIEW}?{query}")).await;
        let plan = json(&body(plan).await)["fileCount"].as_u64().unwrap();
        let archive = recordings.get(&format!("{RANGE}?{query}")).await;
        let status = archive.status().as_u16();
        if status == 200 {
            let files = untar(&body(archive).await);
            assert!(files[0].1 == b"road" && files[1].1 == b"log" && files.len() == 3);
        }
        let mut single = [0; 2];
        for (status, kind) in single.iter_mut().zip(["fcamera", "rlog"]) {
            let uri = format!("/api/dashcam/download/route--0/{kind}");
            *status = recordings.get(&uri).await.status().as_u16();
        }
        (plan, status, single)
    };
    assert_eq!(served().await, (0, 404, [404, 404])); // just made
    for time in [now - 60, now + 60] {
        for lock in locks {
            set_time(&folder.join(lock), time);
        }
        assert_eq!(served().await, (0, 404, [404, 404]));
    }
    for time in [now - 200, now + 400 * 86400] {
        for lock in locks {
            set_time(&folder.join(lock), time);
        }
        assert_eq!(served().await, (2, 200, [200, 200]));
    }
    // One file's own lock is still new.
    set_time(&folder.join(locks[1]), now);
    assert!(selectors::is_locked(&folder, "fcamera.hevc"));
    assert!(!selectors::is_locked(&folder, "rlog.zst"));
    // The clock jumped during a drive: the lock looks old, the recording is still growing.
    set_time(&folder.join(locks[1]), now - 86400);
    set_time(&folder.join("fcamera.hevc"), now);
    assert!(selectors::is_locked(&folder, "fcamera.hevc"));
    assert!(!selectors::is_locked(&folder, "rlog.zst"));
}

const LARGE: usize = 5 * 1024 * 1024 + 7;
fn large(seed: usize) -> Vec<u8> {
    (0..LARGE).map(|i| ((i + seed) % 251) as u8).collect()
}

#[tokio::test]
async fn a_member_locked_or_removed_while_streaming_is_left_out_and_reported() {
    let recordings = Recordings::new();
    let (first, second) = (large(1), large(2));
    recordings.add("r--0", "2026-12-11T13:21:00", &[("fcamera.hevc", &first)]);
    let locked = recordings.add("r--1", "2026-12-11T13:22:00", &[("fcamera.hevc", b"x")]);
    let removed = recordings.add("r--2", "2026-12-11T13:23:00", &[("fcamera.hevc", b"x")]);
    recordings.add("r--3", "2026-12-11T13:24:00", &[("fcamera.hevc", &second)]);
    let query = "start=2026-12-11T13:20&end=2026-12-11T13:24&kind=road";
    let response = recordings.get(&format!("{RANGE}?{query}")).await;
    let mut stream = response.into_body();
    let mut archive = stream
        .frame()
        .await
        .unwrap()
        .unwrap()
        .into_data()
        .unwrap()
        .to_vec();
    fs::write(locked.join("fcamera.lock"), "").unwrap();
    fs::remove_dir_all(removed).unwrap();
    while let Some(frame) = stream.frame().await {
        let piece = frame.unwrap().into_data().unwrap();
        assert!(piece.len() <= 1024 * 1024 + BLOCK); // never a whole recording at once
        archive.extend_from_slice(&piece);
    }
    let files = untar(&archive);
    let paths = files
        .iter()
        .map(|(name, _)| name.as_str())
        .collect::<Vec<_>>();
    assert_eq!(
        paths,
        ["r--0/fcamera.hevc", "r--3/fcamera.hevc", "manifest.json"]
    );
    assert!(files[0].1 == first && files[1].1 == second);
    let manifest = json(&files[2].1);
    assert_eq!(manifest["fileCount"], 2);
    assert_eq!(manifest["bytes"], 2 * LARGE);
    assert_eq!(manifest["missing"], serde_json::json!({"road": 2}));
    assert_eq!(
        manifest["omittedWhileStreaming"],
        serde_json::json!([{"segment": "r--1", "kind": "road", "file": "fcamera.hevc"},
            {"segment": "r--2", "kind": "road", "file": "fcamera.hevc"}])
    );
    let at = |time: &str| epoch(&format!("2026-12-11T13:{time}"));
    assert_eq!(
        manifest["gaps"],
        serde_json::json!([{"startEpoch": at("21"), "endEpoch": at("23")}])
    );
}

#[tokio::test]
async fn a_cut_recording_ends_the_download_with_an_error_and_a_client_that_leaves_closes_it() {
    let recordings = Recordings::new();
    let folder = recordings.add(
        "r--0",
        "2026-12-11T13:21:00",
        &[("fcamera.hevc", &large(0))],
    );
    let path = fs::canonicalize(folder.join("fcamera.hevc")).unwrap();
    let is_open = || {
        fs::read_dir("/proc/self/fd")
            .unwrap()
            .any(|entry| fs::read_link(entry.unwrap().path()).is_ok_and(|target| target == path))
    };
    let uris = [
        "/api/dashcam/download/r--0/fcamera".to_owned(),
        format!("{RANGE}?start=2026-12-11T13:20&end=2026-12-11T13:21&kind=road"),
    ];
    for uri in &uris {
        let mut stream = recordings.get(uri).await.into_body();
        for _ in 0..2 {
            stream.frame().await.unwrap().unwrap();
        }
        assert!(is_open());
        drop(stream);
        assert!(!is_open(), "{uri}");
    }
    for uri in &uris {
        let mut stream = recordings.get(uri).await.into_body();
        for _ in 0..2 {
            stream.frame().await.unwrap().unwrap();
        }
        File::options()
            .write(true)
            .open(&path)
            .unwrap()
            .set_len(2 * 1024 * 1024 + 9)
            .unwrap();
        assert!(stream.collect().await.is_err(), "{uri}");
        fs::write(&path, large(0)).unwrap();
        set_time(&path, epoch("2026-12-11T13:21:00"));
    }
}

#[test]
fn a_long_segment_name_goes_to_the_header_s_prefix() {
    let folder = format!("{}--1", "a".repeat(120));
    let mut archive = tar_header(&folder, "rlog.zst", 0, -5).to_vec();
    archive.extend([0; 2 * BLOCK]);
    assert_eq!(
        untar(&archive),
        [(format!("{folder}/rlog.zst"), Vec::new())]
    );
    assert!(is_segment_name(&folder) && !is_segment_name(&format!("{}--1", "a".repeat(160))));
}

#[test]
fn boundaries_carry_the_browser_offset_and_default_to_kst() {
    let kst = range_query("start=2026-12-11T13:22&end=2026-12-11T13:24:30&kind=rlog")
        .ok()
        .unwrap();
    assert_eq!(kst.start.timestamp(), epoch("2026-12-11T13:22:00+09:00"));
    assert_eq!(zone_label(&kst.start), "KST");
    // The same wall times in New York (UTC-5) are 14 hours later.
    let ny = range_query("start=2026-12-11T13:22-05:00&end=2026-12-11T13:24:30%2D05:00&kind=road")
        .ok()
        .unwrap();
    assert_eq!(ny.start.timestamp(), kst.start.timestamp() + 14 * 3600);
    assert_eq!(zone_label(&ny.start), "UTC-0500");
    // `%2B09:00` and an unescaped `+` (a space after decoding) both mean +09:00.
    let plus = range_query("start=2026-12-11T13:22%2B09:00&end=2026-12-11T13:24+09:00&kind=rlog")
        .ok()
        .unwrap();
    assert_eq!(plus.start, kst.start);
    // A DST change: the order is judged with both offsets applied.
    assert!(
        range_query("start=2026-11-01T01:50-04:00&end=2026-11-01T01:10-05:00&kind=rlog").is_ok()
    );
    assert!(
        range_query("start=2026-11-01T01:50-04:00&end=2026-11-01T00:40-05:00&kind=rlog").is_err()
    );
    for bad in ["%2B9:00", "%2B15:00", "%2B09:60", "*09:00", "%2B09-00"] {
        let raw = format!("start=2026-12-11T13:22{bad}&end=2026-12-11T13:24&kind=rlog");
        assert!(range_query(&raw).is_err(), "{bad}");
    }
}
