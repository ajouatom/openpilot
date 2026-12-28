use super::*;
use crate::http::{api, method_not_allowed, response_headers};
use axum::{
    body::{Body, to_bytes},
    middleware,
};
use tower::ServiceExt;

const HOST: &str = "127.0.0.1:31337";
const JS: &str = "/assets/index-Cbia0-hv.js";

struct Bundle(PathBuf);

impl Bundle {
    fn new() -> Self {
        let mut bytes = [0; 16];
        getrandom::fill(&mut bytes).unwrap();
        let root =
            std::env::temp_dir().join(format!("cw-static-{:032x}", u128::from_le_bytes(bytes)));
        fs::create_dir(&root).unwrap();
        fs::create_dir(root.join("assets")).unwrap();
        fs::write(root.join("index.html"), "web").unwrap();
        fs::write(root.join("intro.html"), "intro").unwrap();
        fs::write(root.join(&JS[1..]), "module").unwrap();
        fs::write(root.join("assets/debug.js"), "unpublished").unwrap();
        Self(root)
    }
}

impl Drop for Bundle {
    fn drop(&mut self) {
        fs::remove_dir_all(&self.0).unwrap();
    }
}

fn request(method: &str, path: &str) -> Request {
    Request::builder()
        .method(method)
        .uri(path)
        .header(header::HOST, HOST)
        .header("sec-fetch-site", "none")
        .body(Body::empty())
        .unwrap()
}

async fn send(app: &Router, req: Request, status: u16) -> (HeaderMap, Bytes) {
    let res = app.clone().oneshot(req).await.unwrap();
    assert_eq!(res.status(), status);
    let (parts, body) = res.into_parts();
    if status >= 400 {
        assert_eq!(parts.headers[header::CACHE_CONTROL], "no-store");
        assert_eq!(
            parts.headers[header::CONTENT_TYPE],
            "application/problem+json"
        );
    }
    (parts.headers, to_bytes(body, 2048).await.unwrap())
}

#[tokio::test]
async fn only_published_paths_serve_the_snapshot_and_revalidate() {
    let fixture = Bundle::new();
    let access = Access::new(HOST.parse().unwrap());
    let app = api(access.clone())
        .merge(bundle(&access, &fixture.0, SITE).unwrap())
        .method_not_allowed_fallback(method_not_allowed)
        .fallback(not_found)
        .layer(middleware::from_fn(response_headers));
    drop(fixture);

    let (headers, body) = send(&app, request("GET", "/logs/trips/car_1-2/?t=7"), 200).await;
    assert_eq!(body, "web");
    assert_eq!(headers[header::CONTENT_TYPE], HTML);
    assert_eq!(headers[header::CACHE_CONTROL], REVALIDATE);
    assert_eq!(headers[header::X_CONTENT_TYPE_OPTIONS], "nosniff");
    let csp = headers[header::CONTENT_SECURITY_POLICY].to_str().unwrap();
    assert!(
        csp.ends_with(
            "; connect-src 'self' ws://127.0.0.1:31337 https://carrot-mcp.shind0.synology.me"
        ),
        "{csp}"
    );
    assert!(csp.contains("img-src 'self' blob:;"));
    assert!(csp.contains("media-src 'self' blob:;"));
    assert!(csp.contains("script-src 'self' 'wasm-unsafe-eval';"));
    assert!(!csp.contains("unsafe-inline") && !csp.contains("'unsafe-eval'"));
    for method in ["GET", "HEAD"] {
        let (headers, _) = send(&app, request(method, "/xiaoge?lang=ko&v=1"), 302).await;
        assert_eq!(headers[header::LOCATION], "/xiaoge/?lang=ko&v=1");
        let (headers, page) = send(&app, request(method, "/xiaoge/?lang=ko"), 200).await;
        assert_eq!(headers[header::CACHE_CONTROL], "no-store");
        assert_eq!(page, if method == "HEAD" { "" } else { "web" });
    }
    send(&app, request("GET", "/xiaoge/api/unknown"), 404).await;
    assert_eq!(
        send(&app, request("GET", "/intro/review"), 200).await.1,
        "intro"
    );

    let tag = &headers[header::ETAG];
    let mut req = request("GET", "/");
    req.headers_mut().insert(
        header::IF_NONE_MATCH,
        format!("\"old\", {}", &tag.to_str().unwrap()[2..])
            .parse()
            .unwrap(),
    );
    let (headers, body) = send(&app, req, 304).await;
    assert!(body.is_empty());
    assert_eq!(headers[header::ETAG], *tag);
    let mut req = request("HEAD", JS);
    req.headers_mut().insert(header::IF_NONE_MATCH, tag.clone());
    let (headers, body) = send(&app, req, 200).await;
    assert!(body.is_empty());
    assert_eq!(
        headers[header::CONTENT_TYPE],
        "text/javascript; charset=utf-8"
    );
    assert_eq!(headers[header::CONTENT_LENGTH], "6");
    assert_eq!(headers[header::CACHE_CONTROL], IMMUTABLE);

    for path in [
        "/api/v1/unknown",
        "/api/params_bulk",
        "/settings/intro.html",
        "/settings/%2e%2e",
        "/system/unknown",
        "/assets/debug.js",
        "/assets/missing.js",
        "/assets/../index.html",
        "/assets/%2e%2e/index.html",
        "/manifest.json",
    ] {
        send(&app, request("GET", path), 404).await;
    }
    for path in ["/api/v1/health", "/", JS] {
        send(&app, request("POST", path), 405).await;
    }
    for (key, value) in [("host", "untrusted"), ("sec-fetch-site", "cross-site")] {
        let mut req = request("GET", JS);
        req.headers_mut()
            .insert(key, HeaderValue::from_static(value));
        send(&app, req, 403).await;
    }
}

fn encoded(method: &str, path: &str, accept: &str) -> Request {
    let mut req = request(method, path);
    req.headers_mut()
        .insert(header::ACCEPT_ENCODING, accept.parse().unwrap());
    req
}

#[tokio::test]
async fn assets_negotiate_once_per_request_from_the_immutable_snapshot() {
    let fixture = Bundle::new();
    let access = Access::new(HOST.parse().unwrap());
    let js = &JS[1..];
    // Distinct payloads stand in for verified build output. The package and
    // browser tests compare actual decompressed content with the original.
    fs::write(fixture.0.join(format!("{js}.br")), "br").unwrap();
    fs::write(fixture.0.join(format!("{js}.gz")), "gzip").unwrap();
    let app = bundle(&access, &fixture.0, SITE)
        .unwrap()
        .fallback(not_found)
        .layer(middleware::from_fn(response_headers));
    drop(fixture);
    let (plain, bytes) = send(&app, request("GET", JS), 200).await;
    assert_eq!(bytes, "module");
    assert_eq!(plain[header::VARY], "Accept-Encoding");
    assert!(!plain.contains_key(header::CONTENT_ENCODING));
    for (accept, expected) in [
        ("gzip, br", "br"),
        ("br;q=0.25, GZIP; Q=0.5", "gzip"),
        ("br;q=0, *", "gzip"),
        ("gzip;q=0.2, identity;q=0.8", "module"),
        ("*;q=0, br;q=0.001", "br"),
        ("*;q=0, identity", "module"),
        ("br;q=1.1, gzip;q=0.0001", "module"),
        ("", "module"),
    ] {
        let (headers, bytes) = send(&app, encoded("GET", JS, accept), 200).await;
        assert_eq!(bytes, expected, "{accept}");
        assert_eq!(headers[header::VARY], "Accept-Encoding");
        assert_eq!(headers[header::CONTENT_TYPE], plain[header::CONTENT_TYPE]);
        assert_eq!(headers[header::CACHE_CONTROL], IMMUTABLE);
        if expected != "module" {
            assert_eq!(headers[header::CONTENT_ENCODING], expected);
            assert_ne!(headers[header::ETAG], plain[header::ETAG]);
        }
    }
    let mut req = encoded("HEAD", JS, "gzip;q=0.5");
    req.headers_mut()
        .append(header::ACCEPT_ENCODING, HeaderValue::from_static("br"));
    let (head, body) = send(&app, req, 200).await;
    assert!(body.is_empty());
    assert_eq!(head[header::CONTENT_ENCODING], "br");
    assert_eq!(head[header::CONTENT_LENGTH], "2");
    for (accept, status) in [("br", 304), ("gzip", 200)] {
        let mut req = encoded("GET", JS, accept);
        req.headers_mut()
            .insert(header::IF_NONE_MATCH, head[header::ETAG].clone());
        let (headers, _) = send(&app, req, status).await;
        assert_eq!(headers[header::VARY], "Accept-Encoding");
        assert_eq!(headers[header::CONTENT_ENCODING], accept);
    }
    send(&app, encoded("GET", JS, "br;q=0, *;q=0"), 406).await;
    for ext in ["br", "gz"] {
        send(&app, request("GET", &format!("{JS}.{ext}")), 404).await;
    }
}

#[tokio::test]
async fn the_drawing_program_and_its_font_are_large_typed_and_compressed() {
    let fixture = Bundle::new();
    let access = Access::new(HOST.parse().unwrap());
    let large = vec![7; LARGE + 1];
    let assets = [
        ("assets/carrot_vision-Ab_1-xYz.wasm", "application/wasm"),
        ("assets/PretendardVariable-Cbia0-hv.ttf", "font/ttf"),
    ];
    for (name, _) in assets {
        fs::write(fixture.0.join(name), &large).unwrap();
        fs::write(fixture.0.join(format!("{name}.gz")), "small").unwrap();
    }
    let app = bundle(&access, &fixture.0, SITE)
        .unwrap()
        .layer(middleware::from_fn(response_headers));
    // An update may replace the files while the web still runs.
    drop(fixture);
    for (name, mime) in assets {
        let path = format!("/{name}");
        let response = app.clone().oneshot(request("GET", &path)).await.unwrap();
        assert_eq!(response.headers()[header::CONTENT_TYPE], mime);
        assert_eq!(response.headers()[header::CACHE_CONTROL], IMMUTABLE);
        let body = to_bytes(response.into_body(), usize::MAX).await.unwrap();
        assert_eq!(body, large);
        let (headers, body) = send(&app, encoded("GET", &path, "gzip"), 200).await;
        assert_eq!(headers[header::CONTENT_ENCODING], "gzip");
        assert_eq!(body, "small");
    }
}

#[test]
fn rejects_oversize_and_linked_files() {
    let fixture = Bundle::new();
    let root = &fixture.0;
    let access = Access::new(HOST.parse().unwrap());
    let extra = root.join(format!("{}.gz", &JS[1..]));
    File::create(&extra)
        .unwrap()
        .set_len(MAX_BYTES as u64)
        .unwrap();
    assert!(bundle(&access, root, SITE).is_none());
    fs::remove_file(&extra).unwrap();
    let index = root.join("index.html");
    File::create(&index)
        .unwrap()
        .set_len(MAX_BYTES as u64 + 1)
        .unwrap();
    assert!(bundle(&access, root, SITE).is_none());
    #[cfg(unix)]
    {
        use std::os::unix::fs::symlink;
        fs::write(&index, "web").unwrap();
        symlink(root.join("intro.html"), &extra).unwrap();
        assert!(bundle(&access, root, SITE).is_none());
        fs::remove_file(&extra).unwrap();
        fs::remove_file(&index).unwrap();
        symlink(root.join("intro.html"), &index).unwrap();
        assert!(bundle(&access, root, SITE).is_none());
        fs::remove_file(&index).unwrap();
        fs::write(&index, "web").unwrap();
        fs::rename(root.join("assets"), root.join("other")).unwrap();
        symlink(root.join("other"), root.join("assets")).unwrap();
        assert!(bundle(&access, root, SITE).is_none());
    }
}

#[tokio::test]
async fn guest_snapshot_is_bound_to_one_session_and_has_no_owner_routes() {
    let fixture = Bundle::new();
    let access = Access::new(HOST.parse().unwrap());
    let support = fixture.0.join("support");
    let guest_js = "/assets/guest-Qw1_23-4.js";
    let path = "/support/terminal/id_1-2";
    let guest = || guest_bundle(&access, &fixture.0, "id_1-2");
    assert!(guest().is_none());
    fs::create_dir_all(support.join("assets")).unwrap();
    fs::write(support.join("guest.html"), "guest").unwrap();
    assert!(guest().is_none());
    fs::write(support.join(&guest_js[1..]), "client").unwrap();
    assert!(guest_bundle(&access, &fixture.0, "{id}").is_none());
    fs::write(support.join(format!("{}.gz", &guest_js[1..])), "guest gz").unwrap();
    let wrap = |app: Router| {
        app.method_not_allowed_fallback(method_not_allowed)
            .fallback(not_found)
            .layer(middleware::from_fn(response_headers))
    };
    let app = wrap(guest().unwrap());
    let owner = wrap(bundle(&access, &fixture.0, SITE).unwrap());
    drop(fixture);

    let (headers, body) = send(&app, request("GET", path), 200).await;
    assert_eq!(body, "guest");
    assert_eq!(headers[header::CACHE_CONTROL], "no-store");
    let csp = headers[header::CONTENT_SECURITY_POLICY].to_str().unwrap();
    assert!(
        csp.strip_prefix(CSP)
            .unwrap()
            .starts_with("; connect-src 'self' ws://")
    );
    let (headers, body) = send(&app, request("GET", guest_js), 200).await;
    assert_eq!(body, "client");
    assert_eq!(headers[header::CACHE_CONTROL], IMMUTABLE);
    let (headers, bytes) = send(&app, encoded("GET", guest_js, "gzip"), 200).await;
    assert_eq!(headers[header::CONTENT_ENCODING], "gzip");
    assert_eq!(bytes, "guest gz");
    let (_, bytes) = send(&owner, encoded("GET", JS, "gzip"), 200).await;
    assert_eq!(bytes, "module");
    send(&owner, encoded("GET", JS, "identity;q=0, br"), 406).await;
    for other in [
        "/",
        "/terminal",
        "/api/v1/health",
        "/api/v1/support/stream",
        JS,
        "/guest.html",
        "/support/guest.html",
        "/support/terminal/other",
        "/support/terminal/id_1-2/",
        "/support/terminal/%69d_1-2",
    ] {
        send(&app, request("GET", other), 404).await;
    }
    for other in [path, guest_js, "/support/guest.html"] {
        send(&owner, request("GET", other), 404).await;
    }
    send(&app, request("POST", path), 405).await;
    let mut cross = request("GET", path);
    cross
        .headers_mut()
        .insert("sec-fetch-site", HeaderValue::from_static("cross-site"));
    send(&app, cross, 403).await;
}

#[tokio::test]
async fn the_recovery_port_shows_only_its_own_page() {
    let fixture = Bundle::new();
    let access = Access::new(HOST.parse().unwrap());
    assert!(bundle(&access, &fixture.0, RECOVERY).is_none());
    fs::write(fixture.0.join("recovery.html"), "recovery").unwrap();
    let wrap = |app: Router| {
        app.fallback(not_found)
            .layer(middleware::from_fn(response_headers))
    };
    let app = wrap(bundle(&access, &fixture.0, RECOVERY).unwrap());
    let (_, body) = send(&app, request("GET", "/"), 200).await;
    assert_eq!(body, "recovery");
    let (_, body) = send(&app, request("GET", JS), 200).await;
    assert_eq!(body, "module");
    for path in ["/settings", "/intro", "/xiaoge/", "/recovery.html"] {
        send(&app, request("GET", path), 404).await;
    }
    let app = wrap(bundle(&access, &fixture.0, SITE).unwrap());
    send(&app, request("GET", "/recovery.html"), 404).await;
}
