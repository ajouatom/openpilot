//! Source: features/dashcam/downloads.py: preview and stream original dashcam files for a time range.
use super::{mime::DownloadMime, pages, selectors, Failure, Service};
use crate::{
    http::{stream, Body},
    http_response::{json_response, text},
    static_web::read_piece,
    Error, Value,
};
use bytes::Bytes;
use chrono::{DateTime, FixedOffset, NaiveDate, NaiveDateTime};
use hyper::{
    header::{self, HeaderMap, HeaderValue},
    Method, Request, Response, StatusCode,
};
use rustix::fs::{Mode, OFlags};
use serde::{Serialize, Serializer};
use std::{
    fs::{self, File, Metadata},
    io,
    os::{fd::AsRawFd, unix::fs::MetadataExt},
    path::{Path, PathBuf},
    sync::Arc,
};

const PREVIEW: &str = "/api/dashcam/download-preview";
const RANGE: &str = "/api/dashcam/download-range";
const RANGE_KINDS: [&str; 3] = ["road", "wide", "rlog"];
const KST_SECONDS: i64 = 9 * 60 * 60;
const BLOCK: usize = 512;
/// The 11 octal digits of a ustar size field.
const TAR_SIZE_LIMIT: u64 = 8 << 30;

pub fn matches(path: &str) -> bool {
    path == PREVIEW || path == RANGE
}

/// `fcamera`, `ecamera` and `dcamera` are this branch's names for the original's road, wide and driver.
fn sources(kind: &str) -> &'static [&'static str] {
    match kind {
        "road" | "fcamera" => &selectors::ROAD_CAMERA_NAMES,
        "wide" | "ecamera" => &selectors::WIDE_CAMERA_NAMES,
        // recorded locally on C4 or with RecordFront; single download only
        "driver" | "dcamera" => &["dcamera.hevc"],
        "qcamera" => &selectors::RECORDED_VIDEO_NAMES,
        "rlog" => &selectors::RLOG_NAMES,
        "qlog" => &selectors::QLOG_NAMES,
        _ => &[],
    }
}

/// `[A-Za-z0-9_.-]+--[0-9]+`, and short enough for a ustar path prefix (a device's names have 22 bytes).
fn is_segment_name(name: &str) -> bool {
    name.len() <= 155
        && name.rsplit_once("--").is_some_and(|(route, index)| {
            !route.is_empty()
                && !index.is_empty()
                && index.bytes().all(|byte| byte.is_ascii_digit())
                && route
                    .bytes()
                    .all(|byte| byte.is_ascii_alphanumeric() || b"_.-".contains(&byte))
        })
}

fn segment_folder(service: &Service, segment: &str) -> Result<PathBuf, Failure> {
    if !is_segment_name(segment) {
        return Err(Failure::http(400, "bad segment name"));
    }
    let folder = super::metadata::directory(service, &Value::text(segment))?;
    // The segment itself, not a link to another folder.
    match (fs::canonicalize(&service.root), fs::canonicalize(&folder)) {
        (Ok(root), Ok(real)) if real == root.join(segment) => Ok(folder),
        _ => Err(Failure::http(404, "segment not found")),
    }
}

fn file_name(path: &Path) -> String {
    let name = path.file_name().unwrap_or_default();
    name.to_string_lossy().into_owned()
}

/// The finished recording of `kind` in this segment.
fn recorded(folder: &Path, kind: &str) -> Option<(PathBuf, u64)> {
    sources(kind).iter().find_map(|name| {
        let path = folder.join(name);
        let metadata = fs::symlink_metadata(&path).ok()?;
        (metadata.is_file() && metadata.len() > 0 && !selectors::is_locked(folder, name))
            .then_some((path, metadata.len()))
    })
}

/// Opens a selected recording. It was selected by path a moment ago, so a lock that appeared since is honored, and the
/// folder and the name are opened separately without following links: neither can be swapped for a symlink.
fn open_recording(path: &Path) -> io::Result<(File, Metadata)> {
    let missing = || io::Error::from(io::ErrorKind::NotFound);
    let (folder, name) = path.parent().zip(path.file_name()).ok_or_else(missing)?;
    let flags = OFlags::RDONLY | OFlags::NOFOLLOW | OFlags::CLOEXEC;
    let folder = rustix::fs::open(folder, flags | OFlags::DIRECTORY, Mode::empty())?;
    let file = rustix::fs::openat(&folder, name, flags | OFlags::NONBLOCK, Mode::empty())?;
    let file = File::from(file);
    let metadata = file.metadata()?;
    if !metadata.is_file() || metadata.len() == 0 {
        return Err(missing());
    }
    let folder = PathBuf::from(format!("/proc/self/fd/{}", folder.as_raw_fd()));
    if selectors::is_locked(&folder, &name.to_string_lossy()) {
        return Err(missing());
    }
    Ok((file, metadata))
}

fn no_store() -> HeaderMap {
    HeaderMap::from_iter([
        (header::CACHE_CONTROL, HeaderValue::from_static("no-store")),
        (
            header::X_CONTENT_TYPE_OPTIONS,
            HeaderValue::from_static("nosniff"),
        ),
    ])
}

/// One recording for /api/dashcam/download/{segment}/{kind}: the open file and its headers.
pub(super) fn artifact(
    service: &Service,
    mime: &DownloadMime,
    segment: &str,
    kind: &str,
) -> Result<(File, HeaderMap), Failure> {
    let missing = || Failure::http(404, "artifact not found");
    let folder = segment_folder(service, segment)?;
    let (path, _) = recorded(&folder, kind).ok_or_else(missing)?;
    let (file, _) = open_recording(&path).map_err(|_| missing())?;
    let name = file_name(&path);
    let value = |value: &str| {
        HeaderValue::from_str(value).map_err(|error| Error::Source(error.to_string()))
    };
    let mut headers = no_store();
    headers.insert(header::CONTENT_TYPE, value(&mime.content_type(&name)?)?);
    headers.insert(
        header::CONTENT_DISPOSITION,
        value(&format!("attachment; filename=\"{segment}--{name}\""))?,
    );
    Ok((file, headers))
}

struct Query {
    start: DateTime<FixedOffset>,
    end: DateTime<FixedOffset>,
    kinds: Vec<&'static str>,
}

/// `YYYY-MM-DDTHH:MM` with optional `:SS`, as Python's `datetime.fromisoformat` takes it.
fn local_time(text: &str) -> Option<NaiveDateTime> {
    let text = match text.len() {
        16 => format!("{text}:00"),
        _ => text.to_owned(),
    };
    let shape = b"0000-00-00T00:00:00";
    if text.len() != shape.len()
        || !text.bytes().zip(shape).all(|(byte, shape)| match shape {
            b'0' => byte.is_ascii_digit(),
            other => byte == *other,
        })
    {
        return None;
    }
    let part = |start: usize, end: usize| text[start..end].parse::<u32>().ok();
    let year = i32::try_from(part(0, 4)?).ok().filter(|year| *year > 0)?;
    NaiveDate::from_ymd_opt(year, part(5, 7)?, part(8, 10)?)?.and_hms_opt(
        part(11, 13)?,
        part(14, 16)?,
        part(17, 19)?,
    )
}

/// The web page sends each boundary with its browser's UTC offset
/// (`2026-12-11T13:24:00+09:00`). Without one (a cached or the new web page
/// built before this) the time is KST, as that page labels it.
fn boundary(value: &str) -> Option<DateTime<FixedOffset>> {
    let (time, offset) = match value.len() {
        16 | 19 => (value, KST_SECONDS),
        22 | 25 => {
            let (time, offset) = value.split_at_checked(value.len() - 6)?;
            (time, utc_offset(offset)?)
        }
        _ => return None,
    };
    let zone = FixedOffset::east_opt(i32::try_from(offset).ok()?)?;
    local_time(time)?.and_local_timezone(zone).single()
}

fn utc_offset(value: &str) -> Option<i64> {
    let [sign, h1, h2, b':', m1, m2] = value.as_bytes() else {
        return None;
    };
    // `+` arrives as a space when a client sends it unescaped in a query.
    let sign = match sign {
        b'+' | b' ' => 1,
        b'-' => -1,
        _ => return None,
    };
    let two = |a: &u8, b: &u8| {
        (a.is_ascii_digit() && b.is_ascii_digit()).then(|| i64::from((a - b'0') * 10 + (b - b'0')))
    };
    let (hours, minutes) = (two(h1, h2)?, two(m1, m2)?);
    (hours <= 14 && minutes < 60).then_some(sign * (hours * 3600 + minutes * 60))
}

fn zone_label(time: &DateTime<FixedOffset>) -> String {
    let seconds = i64::from(time.offset().local_minus_utc());
    if seconds == KST_SECONDS {
        return "KST".into();
    }
    let sign = if seconds < 0 { '-' } else { '+' };
    let minutes = seconds.unsigned_abs() / 60;
    format!("UTC{sign}{:02}{:02}", minutes / 60, minutes % 60)
}

fn range_query(query: &str) -> Result<Query, Failure> {
    let values = |name: &str| {
        url::form_urlencoded::parse(query.as_bytes())
            .filter(|(key, _)| key == name)
            .map(|(_, value)| value.into_owned())
            .collect::<Vec<_>>()
    };
    let time = |name: &str| match values(name).as_slice() {
        [value] => boundary(value),
        _ => None,
    };
    let (Some(start), Some(end)) = (time("start"), time("end")) else {
        return Err(Failure::http(400, "invalid date or time"));
    };
    if start >= end {
        return Err(Failure::http(400, "end must be after start"));
    }
    let requested = values("kind");
    if requested.is_empty()
        || requested
            .iter()
            .any(|kind| !RANGE_KINDS.contains(&kind.as_str()))
    {
        return Err(Failure::http(400, "choose road, wide or rlog"));
    }
    let kinds = RANGE_KINDS
        .into_iter()
        .filter(|kind| requested.iter().any(|value| value == kind))
        .collect();
    Ok(Query { start, end, kinds })
}

/// A JSON object whose keys keep the order of the requested kinds.
struct ByKind<T>(Vec<(&'static str, T)>);
impl<T: Serialize> Serialize for ByKind<T> {
    fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        serializer.collect_map(self.0.iter().map(|(kind, value)| (kind, value)))
    }
}

#[derive(Serialize, Debug, PartialEq, Clone, Copy)]
#[serde(rename_all = "camelCase")]
struct Span {
    start_epoch: i64,
    end_epoch: i64,
}

#[derive(Serialize)]
struct Segment {
    segment: String,
    #[serde(flatten)]
    time: Span,
    files: ByKind<String>,
    missing: Vec<&'static str>,
}

#[derive(Serialize)]
#[serde(rename_all = "camelCase")]
struct Plan {
    requested: Span,
    kinds: Vec<&'static str>,
    segments: Vec<Segment>,
    included: Vec<Span>,
    gaps: Vec<Span>,
    untimed_count: usize,
    missing: ByKind<usize>,
    file_count: usize,
    bytes: u64,
}

struct Member {
    path: PathBuf,
    segment: usize,
    kind: &'static str,
}

#[derive(Serialize)]
struct Omitted {
    segment: String,
    kind: &'static str,
    file: String,
}

fn coverage(segments: &[Segment], requested: Span) -> (Vec<Span>, Vec<Span>) {
    let mut included: Vec<Span> = Vec::new();
    let mut gaps = Vec::new();
    let mut cursor = requested.start_epoch;
    for segment in segments {
        if segment.files.0.is_empty() {
            continue;
        }
        let time = segment.time;
        match included.last_mut() {
            Some(last) if time.start_epoch <= last.end_epoch => {
                last.end_epoch = last.end_epoch.max(time.end_epoch);
            }
            _ => included.push(time),
        }
        if time.start_epoch > cursor {
            gaps.push(Span {
                start_epoch: cursor,
                end_epoch: time.start_epoch,
            });
        }
        cursor = cursor.max(time.end_epoch);
    }
    if cursor < requested.end_epoch {
        gaps.push(Span {
            start_epoch: cursor,
            end_epoch: requested.end_epoch,
        });
    }
    (included, gaps)
}

fn range_plan(service: &Service, query: &Query) -> Result<(Plan, Vec<Member>), Failure> {
    let requested = Span {
        start_epoch: query.start.timestamp(),
        end_epoch: query.end.timestamp(),
    };
    let mut found = Vec::new();
    let mut untimed_count = 0;
    for route in service.cached_routes()? {
        let names = pages::segments(&route)?
            .iter()
            .filter(|name| name.string().is_ok_and(|name| is_segment_name(&name)))
            .cloned()
            .collect::<Vec<_>>();
        let times = service.catalog.segment_times(&names, &Value::Null)?;
        untimed_count += names.len() - times.len();
        for (name, start_epoch, end_epoch) in times {
            if start_epoch >= requested.end_epoch || end_epoch <= requested.start_epoch {
                continue;
            }
            let name = Value::Text(name).string().map_err(Error::from)?;
            // Retention can remove a segment while it is being enumerated.
            let folder = segment_folder(service, &name).ok();
            let files = query
                .kinds
                .iter()
                .filter_map(|kind| Some((*kind, recorded(folder.as_deref()?, kind)?)))
                .collect::<Vec<_>>();
            let time = Span {
                start_epoch,
                end_epoch,
            };
            found.push((time, name, files));
        }
    }
    found.sort_by(|(first, first_name, _), (second, second_name, _)| {
        (first.start_epoch, first.end_epoch, first_name).cmp(&(
            second.start_epoch,
            second.end_epoch,
            second_name,
        ))
    });

    let mut segments = Vec::new();
    let mut members = Vec::new();
    let mut bytes = 0;
    for (index, (time, segment, files)) in found.into_iter().enumerate() {
        let missing = |kind: &&'static str| !files.iter().any(|(found, _)| found == kind);
        let missing = query.kinds.iter().copied().filter(missing).collect();
        let mut names = Vec::new();
        for (kind, (path, size)) in files {
            names.push((kind, file_name(&path)));
            bytes += size;
            members.push(Member {
                path,
                segment: index,
                kind,
            });
        }
        segments.push(Segment {
            segment,
            time,
            files: ByKind(names),
            missing,
        });
    }
    let (included, gaps) = coverage(&segments, requested);
    let missing = query.kinds.iter().map(|kind| {
        let lacking = segments.iter().filter(|item| item.missing.contains(kind));
        (*kind, lacking.count())
    });
    let missing = ByKind(missing.collect());
    let plan = Plan {
        requested,
        kinds: query.kinds.clone(),
        included,
        gaps,
        untimed_count,
        missing,
        file_count: members.len(),
        bytes,
        segments,
    };
    Ok((plan, members))
}

/// The ustar header Python's tarfile writes for a regular file.
fn tar_header(folder: &str, name: &str, size: u64, modified: i64) -> [u8; BLOCK] {
    let mut block = [0; BLOCK];
    let mut put = |offset: usize, text: &str| {
        block[offset..offset + text.len()].copy_from_slice(text.as_bytes());
    };
    let path = if folder.is_empty() {
        name.to_owned()
    } else {
        format!("{folder}/{name}")
    };
    if path.len() > 100 {
        put(0, name);
        put(345, folder);
    } else {
        put(0, &path);
    }
    put(100, "0000644\x000000000\x000000000\0");
    put(124, &format!("{size:011o}\0{:011o}\0", modified.max(0)));
    put(148, "        0"); // the checksum counts as blanks; type 0: a regular file
    put(257, "ustar\x0000");
    let checksum = block.iter().map(|byte| u32::from(*byte)).sum::<u32>();
    block[148..155].copy_from_slice(format!("{checksum:06o}\0").as_bytes());
    block
}

fn pad(bytes: &mut Vec<u8>, size: u64) {
    let block = BLOCK as u64;
    bytes.resize(
        bytes.len() + (size.next_multiple_of(block) - size) as usize,
        0,
    );
}

/// A TAR written one piece at a time: the recordings, then manifest.json with what the archive really holds.
struct Archive {
    plan: Option<Plan>,
    members: std::vec::IntoIter<Member>,
    /// The member being sent, the bytes left and its size.
    current: Option<(File, u64, u64)>,
    written: u64,
    omitted: Vec<Omitted>,
}
impl Archive {
    fn next(&mut self) -> io::Result<Option<Bytes>> {
        if let Some((file, remaining, size)) = &mut self.current {
            let mut piece = read_piece(file, remaining)?;
            if *remaining == 0 {
                pad(&mut piece, *size);
                self.current = None;
            }
            return Ok(Some(piece.into()));
        }
        let Some(plan) = &mut self.plan else {
            return Ok(None);
        };
        for member in self.members.by_ref() {
            let segment = &mut plan.segments[member.segment];
            let name = file_name(&member.path);
            if let Ok((file, metadata)) = open_recording(&member.path) {
                let size = metadata.len();
                if size < TAR_SIZE_LIMIT {
                    self.written += size;
                    self.current = Some((file, size, size));
                    let header = tar_header(&segment.segment, &name, size, metadata.mtime());
                    return Ok(Some(header.to_vec().into()));
                }
            }
            // Removed or locked since the plan was made: the manifest says so.
            segment.files.0.retain(|(kind, _)| *kind != member.kind);
            segment.missing.push(member.kind);
            for (kind, count) in &mut plan.missing.0 {
                *count += usize::from(*kind == member.kind);
            }
            plan.file_count -= 1;
            self.omitted.push(Omitted {
                segment: segment.segment.clone(),
                kind: member.kind,
                file: name,
            });
        }
        if !self.omitted.is_empty() {
            (plan.included, plan.gaps) = coverage(&plan.segments, plan.requested);
        }
        plan.bytes = self.written;
        #[derive(Serialize)]
        #[serde(rename_all = "camelCase")]
        struct Manifest<'a> {
            #[serde(flatten)]
            plan: &'a Plan,
            omitted_while_streaming: &'a [Omitted],
        }
        let manifest = serde_json::to_vec_pretty(&Manifest {
            plan,
            omitted_while_streaming: &self.omitted,
        })?;
        self.plan = None;
        let size = manifest.len() as u64;
        let mut piece = tar_header("", "manifest.json", size, 0).to_vec();
        piece.extend(manifest);
        pad(&mut piece, size);
        piece.resize(piece.len() + 2 * BLOCK, 0);
        Ok(Some(piece.into()))
    }
}

fn preview_response(plan: &Plan) -> Result<Response<Body>, Error> {
    let plan = serde_json::to_string(plan).map_err(|error| Error::Source(error.to_string()))?;
    json_response(StatusCode::OK, Value::parse(&plan)?, false, "")
}

fn range_response(
    query: &Query,
    plan: Plan,
    members: Vec<Member>,
) -> Result<Response<Body>, Error> {
    let mut archive = Archive {
        plan: Some(plan),
        members: members.into_iter(),
        current: None,
        written: 0,
        omitted: Vec::new(),
    };
    let mut response = Response::new(stream(move || archive.next()));
    let stamp = |time: DateTime<FixedOffset>| time.format("%Y%m%d-%H%M%S");
    let name = format!("{}_{}", stamp(query.start), stamp(query.end));
    let zone = zone_label(&query.start);
    let disposition = format!("attachment; filename=\"carrot-{name}-{zone}.tar\"");
    response.headers_mut().extend([
        (
            header::CONTENT_TYPE,
            HeaderValue::from_static("application/x-tar"),
        ),
        (
            header::CONTENT_DISPOSITION,
            HeaderValue::from_str(&disposition)
                .map_err(|error| Error::Source(error.to_string()))?,
        ),
    ]);
    Ok(response)
}

/// GET /api/dashcam/download-preview and /api/dashcam/download-range: `start` and `end` with a UTC offset (Korean time without), and `kind`.
pub async fn handle<T>(request: Request<T>, service: Arc<Service>) -> Response<Body> {
    let head = request.method() == Method::HEAD;
    if request.method() != Method::GET {
        let mut response = text(
            StatusCode::METHOD_NOT_ALLOWED,
            "405: Method Not Allowed",
            head,
        );
        response
            .headers_mut()
            .insert(header::ALLOW, HeaderValue::from_static("GET"));
        return response;
    }
    let preview = request.uri().path().ends_with("preview");
    let query = request.uri().query().unwrap_or_default().to_owned();
    let result = tokio::task::spawn_blocking(move || {
        let query = range_query(&query)?;
        let (plan, members) = range_plan(&service, &query)?;
        if preview {
            return Ok(preview_response(&plan)?);
        }
        if members.is_empty() {
            return Err(Failure::http(404, "no recordings available for this range"));
        }
        Ok(range_response(&query, plan, members)?)
    })
    .await;
    match result {
        Ok(Ok(mut response)) => {
            response.headers_mut().extend(no_store());
            response
        }
        Ok(Err(error)) => super::file_routes::refused(error, head),
        Err(_) => super::file_routes::failed(head),
    }
}

#[cfg(test)]
#[path = "downloads_tests.rs"]
mod tests;
