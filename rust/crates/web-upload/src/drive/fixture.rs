//! Just enough of the Drive v3 + OAuth token API for tests: folders, files.list by name/parent,
//! resumable upload. Port of `FakeDrive` in `server/tests/test_drive_upload.py`; listens on
//! 127.0.0.1 only.
use super::{
    agent,
    wire::{Config, Endpoints},
    Drive,
};
use std::{
    collections::{BTreeMap, HashMap},
    io::{BufRead, BufReader, Read, Write},
    net::{SocketAddr, TcpListener, TcpStream},
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc, Mutex, MutexGuard,
    },
    thread,
    time::Duration,
};

#[derive(Clone, Debug)]
pub struct Item {
    pub id: String,
    pub name: String,
    pub parent: String,
    pub folder: bool,
    pub data: Vec<u8>,
}
struct Session {
    target: Option<String>,
    name: String,
    parent: String,
    size: usize,
    data: Vec<u8>,
}
#[derive(Default)]
pub struct State {
    /// The token endpoint rejects the refresh token (invalid_grant).
    pub bad_refresh_token: bool,
    /// This many API calls are answered 401 (expired access token).
    pub expired_tokens: usize,
    /// This many chunk PUTs are answered 503.
    pub fail_puts: usize,
    /// This many chunk PUTs find their upload session gone (410).
    pub expire_sessions: usize,
    pub items: Vec<Item>,
    pub puts: usize,
    pub token_requests: usize,
    sessions: HashMap<String, Session>,
    ids: usize,
}
impl State {
    fn new_id(&mut self) -> String {
        self.ids += 1;
        format!("id{}", self.ids)
    }
}

type Answer = (u16, String, String);
fn json(status: u16, value: &serde_json::Value) -> Answer {
    (status, String::new(), value.to_string())
}
fn text<'a>(value: &'a serde_json::Value, key: &str) -> &'a str {
    value.get(key).and_then(|text| text.as_str()).unwrap_or("")
}
fn between<'a>(text: &'a str, start: &str, end: &str) -> &'a str {
    text.split_once(start)
        .and_then(|(_, rest)| rest.split_once(end))
        .map_or("", |(found, _)| found)
}

fn put(state: &mut State, id: &str, headers: &HashMap<String, String>, chunk: &[u8]) -> Answer {
    state.puts += 1;
    if !chunk.is_empty() && state.fail_puts > 0 {
        state.fail_puts -= 1;
        return (503, String::new(), String::new());
    }
    if state.expire_sessions > 0 {
        state.expire_sessions -= 1;
        state.sessions.remove(id);
    }
    let Some(session) = state.sessions.get_mut(id) else {
        return (410, String::new(), String::new());
    };
    // "bytes START-END/SIZE" stores the chunk at START; "bytes */SIZE" only asks for the status
    let start = headers
        .get("content-range")
        .and_then(|range| range.strip_prefix("bytes "))
        .and_then(|range| range.split_once('-'))
        .and_then(|(start, _)| start.parse::<usize>().ok());
    if let Some(start) = start {
        session.data.truncate(start);
        session.data.extend_from_slice(chunk);
    }
    if session.data.len() < session.size {
        let range = match session.data.len() {
            0 => String::new(),
            stored => format!("Range: bytes=0-{}\r\n", stored - 1),
        };
        return (308, range, String::new());
    }
    let (target, data) = (session.target.clone(), session.data.clone());
    let (name, parent) = (session.name.clone(), session.parent.clone());
    match target {
        Some(target) => {
            if let Some(item) = state.items.iter_mut().find(|item| item.id == target) {
                item.data = data;
            }
        }
        None => {
            let id = state.new_id();
            state.items.push(Item {
                id,
                name,
                parent,
                folder: false,
                data,
            });
        }
    }
    json(200, &serde_json::json!({"id": "done"}))
}

fn respond(
    state: &mut State,
    base: &str,
    request: (&str, &str, &str),
    headers: &HashMap<String, String>,
    body: &[u8],
) -> Answer {
    let (method, path, query) = request;
    if (method, path) == ("POST", "/token") {
        state.token_requests += 1;
        return if state.bad_refresh_token {
            json(400, &serde_json::json!({"error": "invalid_grant"}))
        } else {
            json(200, &serde_json::json!({"access_token": "t"}))
        };
    }
    if let Some(id) = path.strip_prefix("/session/") {
        return put(state, id, headers, body);
    }
    let bearer = headers.get("authorization").map(String::as_str);
    if bearer != Some("Bearer t") || state.expired_tokens > 0 {
        state.expired_tokens = state.expired_tokens.saturating_sub(1);
        return json(401, &serde_json::json!({"error": "unauthorized"}));
    }
    let body: serde_json::Value = serde_json::from_slice(body).unwrap_or_default();
    match (method, path) {
        ("GET", "/files") => {
            let query = url::form_urlencoded::parse(query.as_bytes())
                .find(|(key, _)| key == "q")
                .map(|(_, value)| value.into_owned())
                .unwrap_or_default();
            let name = between(&query, "name = '", "' and '");
            let parent = between(&query, "' and '", "' in parents");
            let folder = query.contains("mimeType");
            let files: Vec<_> = state
                .items
                .iter()
                .filter(|item| item.name == name && item.parent == parent && item.folder == folder)
                .map(|item| serde_json::json!({"id": item.id, "size": item.data.len().to_string()}))
                .collect();
            json(200, &serde_json::json!({"files": files}))
        }
        ("POST", "/files") => {
            let id = state.new_id();
            state.items.push(Item {
                id: id.clone(),
                name: text(&body, "name").into(),
                parent: body["parents"][0].as_str().unwrap_or("").into(),
                folder: true,
                data: Vec::new(),
            });
            json(200, &serde_json::json!({"id": id}))
        }
        ("POST", "/upload") | ("PATCH", _) => {
            let id = state.new_id();
            let size = headers
                .get("x-upload-content-length")
                .and_then(|size| size.parse().ok())
                .unwrap_or(0);
            state.sessions.insert(
                id.clone(),
                Session {
                    target: path.strip_prefix("/upload/").map(str::to_owned),
                    name: text(&body, "name").into(),
                    parent: body["parents"][0].as_str().unwrap_or("").into(),
                    size,
                    data: Vec::new(),
                },
            );
            (
                200,
                format!("Location: {base}/session/{id}\r\n"),
                String::new(),
            )
        }
        _ => (404, String::new(), String::new()),
    }
}

fn serve(socket: TcpStream, state: &Mutex<State>, base: &str) -> std::io::Result<()> {
    socket.set_read_timeout(Some(Duration::from_secs(5)))?;
    let mut reader = BufReader::new(socket);
    let mut first = String::new();
    reader.read_line(&mut first)?;
    let mut parts = first.split_whitespace();
    let (method, target) = (parts.next().unwrap_or(""), parts.next().unwrap_or(""));
    let mut headers = HashMap::new();
    loop {
        let mut line = String::new();
        if reader.read_line(&mut line)? == 0 || line == "\r\n" {
            break;
        }
        if let Some((name, value)) = line.split_once(':') {
            headers.insert(name.to_lowercase(), value.trim().to_owned());
        }
    }
    let length = headers
        .get("content-length")
        .and_then(|length| length.parse().ok())
        .unwrap_or(0);
    let mut body = vec![0; length];
    reader.read_exact(&mut body)?;
    let (path, query) = target.split_once('?').unwrap_or((target, ""));
    let (status, extra, payload) = respond(
        &mut state.lock().unwrap_or_else(|error| error.into_inner()),
        base,
        (method, path, query),
        &headers,
        &body,
    );
    write!(
        reader.get_mut(),
        "HTTP/1.1 {status} Fixture\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n{extra}\r\n{payload}",
        payload.len()
    )
}

/// A fake Drive on a local port; dropping it stops the server.
pub struct Fixture {
    address: SocketAddr,
    state: Arc<Mutex<State>>,
    done: Arc<AtomicBool>,
    worker: Option<thread::JoinHandle<()>>,
}
impl Fixture {
    /// # Panics
    /// When no local port can be opened.
    #[must_use]
    pub fn new(state: State) -> Self {
        let listener = TcpListener::bind("127.0.0.1:0").expect("fixture port");
        let address = listener.local_addr().expect("fixture address");
        let state = Arc::new(Mutex::new(state));
        let done = Arc::new(AtomicBool::new(false));
        let (served, stop, base) = (state.clone(), done.clone(), format!("http://{address}"));
        let worker = thread::spawn(move || {
            for socket in listener.incoming() {
                let Ok(socket) = socket else { break };
                if stop.load(Ordering::Acquire) {
                    break;
                }
                // a request the client gave up on is not a fixture failure
                let _ = serve(socket, &served, &base);
            }
        });
        Self {
            address,
            state,
            done,
            worker: Some(worker),
        }
    }
    /// A client for this fake with the Python tests' settings: 4-byte chunks, no backoff delay.
    #[must_use]
    pub fn client(&self) -> Drive {
        let base = format!("http://{}", self.address);
        Drive {
            config: Config {
                client_id: "c".into(),
                client_secret: "s".into(),
                refresh_token: "r".into(),
            },
            endpoints: Endpoints {
                token: format!("{base}/token"),
                files: format!("{base}/files"),
                upload: format!("{base}/upload"),
            },
            agent: agent(),
            token: Mutex::default(),
            folders: Mutex::default(),
            chunk: 4,
            retry_base: Duration::ZERO,
        }
    }
    pub fn state(&self) -> MutexGuard<'_, State> {
        self.state.lock().unwrap_or_else(|error| error.into_inner())
    }
    /// The id of the item at this path below the Drive root.
    #[must_use]
    pub fn path(&self, names: &[&str]) -> Option<String> {
        let state = self.state();
        let mut parent = "root".to_owned();
        for name in names {
            let found = state
                .items
                .iter()
                .find(|item| item.name == *name && item.parent == parent)?;
            parent = found.id.clone();
        }
        Some(parent)
    }
    /// Name and content of everything directly inside a folder id.
    #[must_use]
    pub fn contents(&self, parent: &str) -> BTreeMap<String, Vec<u8>> {
        self.state()
            .items
            .iter()
            .filter(|item| item.parent == parent)
            .map(|item| (item.name.clone(), item.data.clone()))
            .collect()
    }
}
impl Drop for Fixture {
    fn drop(&mut self) {
        self.done.store(true, Ordering::Release);
        // wake the accept loop so it sees the stop flag
        let _ = TcpStream::connect(self.address);
        if let Some(worker) = self.worker.take() {
            let _ = worker.join();
        }
    }
}
