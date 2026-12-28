//! Snapshot the immutable release once. Requests never become filesystem paths.
use std::{
    fs::{self, File},
    hash::{DefaultHasher, Hasher},
    io::{self, Read},
    path::{Path, PathBuf},
    sync::Arc,
};

use axum::{
    Extension, Router,
    body::Bytes,
    extract::Request,
    http::{HeaderMap, HeaderValue, StatusCode, header},
    response::IntoResponse,
    routing::{MethodRouter, get},
};

use super::{Access, ErrorCode, Policy, RequestId, failure, not_found};

pub(super) mod encoding;

#[cfg(test)]
mod tests;

const MAX_BYTES: usize = 48 * 1024 * 1024;
/// The drawing program and its font are fetched once per browser. Their open files
/// stay readable when a release is replaced, and cost no memory in between.
#[cfg_attr(not(unix), allow(dead_code))]
const LARGE: usize = 512 * 1024;
const MAX_ASSETS: usize = 128;
const HTML: &str = "text/html; charset=utf-8";
const REVALIDATE: &str = "no-cache";
const IMMUTABLE: &str = "public, max-age=31536000, immutable";
/// `connect-src` is added per listener: for Safari 15 'self' does not include its sockets.
const CSP: &str = "default-src 'self'; img-src 'self' blob:; media-src 'self' blob:; script-src 'self' 'wasm-unsafe-eval'; style-src 'self'; object-src 'none'; base-uri 'none'; frame-ancestors 'none'; form-action 'self'";

// Keep these entry points aligned with the device router. Never use a global
// SPA fallback: unsupported APIs, files and menu paths must stay JSON errors.
const WEB: &[&str] = &[
    "/",
    "/index.html",
    "/drive",
    "/navigation",
    "/navigation.html",
    "/logs",
    "/settings",
    "/system",
    "/terminal",
    "/carrot",
    "/setting",
    "/tools",
    "/system/terminal",
    "/system/web",
    "/system/display",
    "/system/device",
    "/system/navigation",
    "/system/vehicle",
    "/system/preferences",
    "/system/update",
    "/system/models",
    "/system/backup",
    "/system/diagnostics",
    "/system/danger",
    "/system/update/git",
    "/system/diagnostics/mount",
    "/system/diagnostics/obd",
    "/system/diagnostics/shift",
    "/system/diagnostics/assistant",
    "/system/diagnostics/bluetooth",
    "/settings/{id}",
    "/drive/replay/{id}",
    "/logs/replay/{id}",
    "/logs/trips/{id}",
];
const INTRO: &[&str] = &[
    "/intro",
    "/intro.html",
    "/intro/restore",
    "/intro/car",
    "/intro/hda",
    "/intro/control",
    "/intro/legal",
    "/intro/review",
    "/intro/skip",
    "/intro/done",
];

type Pages = &'static [(&'static str, &'static [&'static str])];
const SITE: Pages = &[("index.html", WEB), ("intro.html", INTRO)];
/// All that the recovery port shows.
const RECOVERY: Pages = &[("recovery.html", &["/", "/index.html"])];

fn static_root() -> Option<PathBuf> {
    let exe = std::env::current_exe()
        .ok()
        .filter(|exe| exe.is_absolute())?;
    Some(exe.parent()?.join("static"))
}

pub(super) fn routes(access: &Access, recovery: bool) -> Router {
    let pages = if recovery { RECOVERY } else { SITE };
    static_root()
        .and_then(|root| bundle(access, &root, pages))
        .unwrap_or_default()
}

#[cfg(target_os = "linux")]
pub(super) fn guest_routes(access: &Access, id: &str) -> Option<Router> {
    guest_bundle(access, &static_root()?, id)
}

// Mounted only on the session listener. Resolve assets relative to its own
// snapshot root, never by filtering the owner's router or serving a directory.
#[cfg(any(target_os = "linux", test))]
fn guest_bundle(access: &Access, root: &Path, id: &str) -> Option<Router> {
    let support = root.join("support");
    if !identifier(id) || !plain_directory(root) || !plain_directory(&support) {
        return None;
    }
    let mut remaining = MAX_BYTES;
    let variants = snapshot(&support, "guest.html", &mut remaining)?;
    let app = Router::new().route(
        &format!("/support/terminal/{id}"),
        resource(access, variants, HTML, "no-store"),
    );
    with_assets(app, access, &support, &mut remaining)
}

fn bundle(access: &Access, root: &Path, pages: Pages) -> Option<Router> {
    if !plain_directory(root) {
        return None;
    }
    let mut remaining = MAX_BYTES;
    let mut app = Router::new();
    for &(name, paths) in pages {
        let variants = snapshot(root, name, &mut remaining)?;
        if name == "index.html" {
            app = app
                .route("/xiaoge", access.guard(Policy::Read, get(vision_redirect)))
                .route(
                    "/xiaoge/",
                    resource(access, variants.clone(), HTML, "no-store"),
                );
        }
        let page = resource(access, variants, HTML, REVALIDATE);
        for &path in paths {
            app = app.route(path, page.clone());
            if path != "/" {
                app = app.route(&format!("{path}/"), page.clone());
            }
        }
    }
    if plain_directory(&root.join("licenses")) {
        for license in [
            "licenses/Pretendard-OFL.txt",
            "licenses/backup.txt",
            "licenses/replay.txt",
            "licenses/terminal.txt",
        ] {
            let variants = snapshot(root, license, &mut remaining)?;
            app = app.route(
                &format!("/{license}"),
                resource(access, variants, "text/plain; charset=utf-8", REVALIDATE),
            );
        }
    }
    with_assets(app, access, root, &mut remaining)
}

fn with_assets(
    mut app: Router,
    access: &Access,
    root: &Path,
    remaining: &mut usize,
) -> Option<Router> {
    let assets = root.join("assets");
    if !plain_directory(&assets) {
        return None;
    }
    let mut has_script = false;
    for (index, entry) in fs::read_dir(assets).ok()?.enumerate() {
        if index >= MAX_ASSETS {
            return None;
        }
        let entry = entry.ok()?;
        let name = entry.file_name();
        let Some(name) = name.to_str() else { continue };
        let Some(mime) = asset_type(name) else {
            continue;
        };
        if entry.file_type().ok()?.is_file() {
            let path = format!("assets/{name}");
            let variants = snapshot(root, &path, remaining)?;
            has_script |= name.ends_with(".js");
            app = app.route(
                &format!("/{path}"),
                resource(access, variants, mime, IMMUTABLE),
            );
        }
    }
    has_script.then_some(app)
}

async fn vision_redirect(request: Request) -> impl IntoResponse {
    let location = match request.uri().query() {
        Some(query) => format!("/xiaoge/?{query}"),
        None => "/xiaoge/".to_owned(),
    };
    (StatusCode::FOUND, [(header::LOCATION, location)])
}

fn plain_directory(path: &Path) -> bool {
    fs::symlink_metadata(path).is_ok_and(|meta| {
        #[cfg(windows)]
        {
            use std::os::windows::fs::MetadataExt;
            if meta.file_attributes() & 0x400 != 0 {
                // FILE_ATTRIBUTE_REPARSE_POINT
                return false;
            }
        }
        meta.is_dir()
    })
}

#[cfg(unix)]
fn open_file(root: &Path, path: &str) -> io::Result<File> {
    use rustix::fs::{Mode, OFlags, open, openat};
    let flags = OFlags::RDONLY | OFlags::CLOEXEC | OFlags::NOFOLLOW | OFlags::NONBLOCK;
    let dirs = flags | OFlags::DIRECTORY;
    let mut dir = open(root, dirs, Mode::empty())?;
    let mut name = path;
    if let Some((parent, file)) = path.split_once('/') {
        dir = openat(&dir, parent, dirs, Mode::empty())?;
        name = file;
    }
    Ok(File::from(openat(
        dir,
        name,
        flags | OFlags::NOCTTY,
        Mode::empty(),
    )?))
}

#[cfg(windows)]
fn open_file(root: &Path, path: &str) -> io::Result<File> {
    use std::os::windows::fs::OpenOptionsExt;
    File::options()
        .read(true)
        .custom_flags(0x0020_0000) // FILE_FLAG_OPEN_REPARSE_POINT
        .open(root.join(path))
}

enum Content {
    Memory(Bytes),
    #[cfg(unix)]
    Disk(Arc<File>, usize),
}

impl Content {
    async fn read(&self) -> io::Result<Bytes> {
        match self {
            Self::Memory(bytes) => Ok(bytes.clone()),
            #[cfg(unix)]
            Self::Disk(file, len) => {
                use std::os::unix::fs::FileExt;
                let (file, len) = (file.clone(), *len);
                tokio::task::spawn_blocking(move || {
                    let mut bytes = vec![0; len];
                    file.read_exact_at(&mut bytes, 0)?;
                    Ok(bytes.into())
                })
                .await?
            }
        }
    }
}

struct Representation {
    content: Content,
    coding: Option<&'static str>,
    etag: HeaderValue,
}

// Load only siblings of registered assets. Older packages have no variants.
// All copies share the same snapshot budget, and none becomes a new route.
fn snapshot(root: &Path, name: &str, remaining: &mut usize) -> Option<Arc<[Representation]>> {
    let original = open_file(root, name).ok()?;
    let mut variants = vec![read_variant(original, None, remaining)?];
    let extension = name.rsplit_once('.').map(|(_, extension)| extension);
    if let Some("js" | "css" | "svg" | "ttf" | "wasm") = extension {
        for (extension, coding) in [("gz", "gzip"), ("br", "br")] {
            match open_file(root, &format!("{name}.{extension}")) {
                Ok(file) => variants.push(read_variant(file, Some(coding), remaining)?),
                Err(error) if error.kind() == io::ErrorKind::NotFound => continue,
                Err(_) => return None,
            }
        }
    }
    Some(variants.into())
}

fn read_variant(
    mut file: File,
    coding: Option<&'static str>,
    remaining: &mut usize,
) -> Option<Representation> {
    let meta = file.metadata().ok()?;
    #[cfg(unix)]
    {
        use std::os::unix::fs::MetadataExt;
        if meta.nlink() != 1 {
            return None;
        }
    }
    if !meta.is_file() || meta.len() == 0 || meta.len() > *remaining as u64 {
        return None;
    }
    let mut bytes = vec![0; meta.len() as usize];
    file.read_exact(&mut bytes).ok()?;
    *remaining -= bytes.len();
    // Weak cache validator only. This does not authenticate a release.
    let mut hash = DefaultHasher::new();
    hash.write(&bytes);
    let etag = HeaderValue::from_str(&format!("W/\"{:016x}\"", hash.finish())).unwrap();
    #[cfg(unix)]
    let content = if bytes.len() > LARGE {
        Content::Disk(file.into(), bytes.len())
    } else {
        Content::Memory(bytes.into())
    };
    #[cfg(not(unix))]
    let content = Content::Memory(bytes.into());
    Some(Representation {
        content,
        coding,
        etag,
    })
}

fn identifier(value: &str) -> bool {
    (1..=128).contains(&value.len())
        && value
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || matches!(b, b'-' | b'_'))
}

fn asset_type(name: &str) -> Option<&'static str> {
    let (stem, ext) = name.rsplit_once('.')?;
    // Vite's eight-character base64url hash may itself contain a hyphen.
    let (base, suffix) = stem.split_at_checked(stem.len().checked_sub(9)?)?;
    if !base.split('.').all(identifier) || !identifier(suffix.strip_prefix('-')?) {
        return None;
    }
    Some(match ext {
        "js" => "text/javascript; charset=utf-8",
        "css" => "text/css; charset=utf-8",
        "svg" => "image/svg+xml",
        "png" => "image/png",
        "woff2" => "font/woff2",
        "ttf" => "font/ttf",
        "wasm" => "application/wasm",
        _ => return None,
    })
}

fn resource(
    access: &Access,
    variants: Arc<[Representation]>,
    mime: &'static str,
    cache: &'static str,
) -> MethodRouter {
    let policy = access.content_policy(CSP);
    let route = get(
        move |Extension(id): Extension<RequestId>, req: Request| async move {
            if mime == HTML {
                let path = req.uri().path().trim_end_matches('/');
                // Check raw nested IDs before any percent decoding.
                if let Some((parent, last)) = path.rsplit_once('/')
                    && !parent.is_empty()
                    && !identifier(last)
                {
                    return not_found(Extension(id)).await;
                }
            }
            let Some(variant) = encoding::select(req.headers(), &variants) else {
                let mut response =
                    failure(id, StatusCode::NOT_ACCEPTABLE, ErrorCode::InvalidRequest);
                response
                    .headers_mut()
                    .insert(header::VARY, HeaderValue::from_static("Accept-Encoding"));
                return response;
            };
            let mut response = if matches_etag(req.headers(), &variant.etag) {
                StatusCode::NOT_MODIFIED.into_response()
            } else if let Ok(bytes) = variant.content.read().await {
                bytes.into_response()
            } else {
                return failure(
                    id,
                    StatusCode::INTERNAL_SERVER_ERROR,
                    ErrorCode::Unavailable,
                );
            };
            let headers = response.headers_mut();
            headers.insert(header::CONTENT_TYPE, HeaderValue::from_static(mime));
            headers.insert(header::CACHE_CONTROL, HeaderValue::from_static(cache));
            headers.insert(header::ETAG, variant.etag.clone());
            if variants.len() > 1 {
                headers.insert(header::VARY, HeaderValue::from_static("Accept-Encoding"));
            }
            if let Some(coding) = variant.coding {
                headers.insert(header::CONTENT_ENCODING, HeaderValue::from_static(coding));
            }
            headers.insert(header::CONTENT_SECURITY_POLICY, policy);
            headers.insert(
                header::X_CONTENT_TYPE_OPTIONS,
                HeaderValue::from_static("nosniff"),
            );
            response
        },
    );
    access.guard(Policy::Read, route)
}

fn matches_etag(headers: &HeaderMap, etag: &HeaderValue) -> bool {
    let opaque = &etag.as_bytes()[2..];
    headers.get_all(header::IF_NONE_MATCH).iter().any(|value| {
        value.to_str().is_ok_and(|line| {
            line.trim() == "*"
                || line
                    .split(',')
                    .map(str::trim)
                    .any(|tag| tag.strip_prefix("W/").unwrap_or(tag).as_bytes() == opaque)
        })
    })
}
