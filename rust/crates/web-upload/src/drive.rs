//! Dashcam segment upload to the owner's own Google Drive (OAuth scope drive.file).
//!
//! Port of `openpilot/selfdrive/carrot/drive_upload.py`. The credentials (client_id, client_secret,
//! refresh_token) live in one JSON file on the device and never leave this module: callers only
//! learn whether Drive is configured. Files go to openpilot/<route>/<segment>/.
#[cfg(any(test, feature = "test-support"))]
pub mod fixture;
#[cfg(test)]
mod tests;
mod wire;

use crate::{compatibility::strip, Error, LocalFiles, Observer, Progress};
use std::{
    collections::HashMap,
    fs::{self, File},
    io::{Read, Seek, SeekFrom},
    path::{Path, PathBuf},
    sync::{Mutex, MutexGuard, PoisonError},
    thread,
    time::Duration,
};
use wire::{
    access_token, after_call, after_chunk, backoff, body_text, content_range, created_id,
    find_call, first_file, folder_call, parse_config, range_end, session_call, token_call, Call,
    ChunkStep, Config, Endpoints, Found, Step, RETRIES,
};

pub const DRIVE_ROOT_FOLDER: &str = "openpilot";
const CONFIG_PATH: &str = "/data/carrot/google_drive.json";
const CHUNK_SIZE: usize = 8 * 1024 * 1024; // resumable chunks must be multiples of 256 KiB
const RETRY_BASE: Duration = Duration::from_secs(1);

#[derive(Debug, thiserror::Error)]
pub enum DriveError {
    #[error("Google token refresh failed ({status} {error}); issue a new refresh token")]
    Token { status: u16, error: String },
    #[error("Drive request failed: {0}")]
    Request(String),
    #[error("Drive {method} failed ({status}): {body}")]
    Status {
        method: &'static str,
        status: u16,
        body: String,
    },
    #[error("Drive request retries exhausted")]
    Exhausted,
    #[error("Drive reply has no {0}")]
    Reply(&'static str),
    #[error("Drive chunk upload failed ({0})")]
    Chunk(String),
    #[error("Drive upload session for {0} kept expiring")]
    Session(String),
}

fn config_path(environment: Option<&str>) -> PathBuf {
    let value = strip(environment.unwrap_or(""));
    PathBuf::from(if value.is_empty() { CONFIG_PATH } else { value })
}
/// The credentials file: CARROT_GOOGLE_DRIVE_CONFIG, else /data/carrot/google_drive.json.
pub fn drive_config_path() -> PathBuf {
    config_path(std::env::var("CARROT_GOOGLE_DRIVE_CONFIG").ok().as_deref())
}

fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex.lock().unwrap_or_else(PoisonError::into_inner)
}
fn agent() -> ureq::Agent {
    ureq::Agent::config_builder()
        .http_status_as_error(false)
        // 308 means "resume incomplete" on an upload session, so redirects are never followed
        .max_redirects(0)
        .max_redirects_will_error(false)
        .proxy(None)
        .timeout_resolve(Some(Duration::from_secs(30)))
        .timeout_connect(Some(Duration::from_secs(30)))
        .timeout_recv_response(Some(Duration::from_secs(120)))
        .timeout_recv_body(Some(Duration::from_secs(120)))
        .user_agent("openpilot-rust-drive-upload")
        .build()
        .new_agent()
}
fn read_config(path: &Path) -> Option<Config> {
    parse_config(&fs::read(path).ok()?)
}
fn read_chunk(file: &mut File, buffer: &mut [u8]) -> std::io::Result<usize> {
    let mut length = 0;
    while length < buffer.len() {
        match file.read(&mut buffer[length..])? {
            0 => break,
            count => length += count,
        }
    }
    Ok(length)
}
fn delta(sent: u64, offset: u64) -> usize {
    usize::try_from(sent.saturating_sub(offset)).unwrap_or(usize::MAX)
}

struct Reply {
    status: u16,
    location: Option<String>,
    range: Option<String>,
    body: Vec<u8>,
}

/// The owner's Drive with loaded credentials. Deliberately has no Debug or Serialize implementation.
pub struct Drive {
    config: Config,
    endpoints: Endpoints,
    agent: ureq::Agent,
    token: Mutex<String>,
    folders: Mutex<HashMap<(String, String), String>>,
    chunk: usize,
    retry_base: Duration,
}

impl Drive {
    /// Reads the credentials file; None when it is missing, unreadable or lacks one of the three values.
    pub fn load(path: &Path) -> Option<Self> {
        Some(Self {
            config: read_config(path)?,
            endpoints: Endpoints::default(),
            agent: agent(),
            token: Mutex::default(),
            folders: Mutex::default(),
            chunk: CHUNK_SIZE,
            retry_base: RETRY_BASE,
        })
    }
    /// Whether the device holds Drive credentials; the only thing the web API learns about them.
    pub fn configured() -> bool {
        read_config(&drive_config_path()).is_some()
    }

    fn request(
        &self,
        method: &str,
        url: &str,
        headers: &[(&'static str, String)],
        body: &[u8],
        token: Option<&str>,
    ) -> Result<Reply, ureq::Error> {
        use ureq::RequestExt;
        let mut builder = ureq::http::Request::builder().method(method).uri(url);
        for (name, value) in headers {
            builder = builder.header(*name, value);
        }
        if let Some(token) = token {
            builder = builder.header("Authorization", format!("Bearer {token}"));
        }
        let mut response = if method == "GET" {
            builder.body(())?.with_agent(&self.agent).run()?
        } else {
            builder.body(body)?.with_agent(&self.agent).run()?
        };
        let header = |name: &str| {
            let value = response.headers().get(name)?.to_str().ok()?;
            Some(value.to_owned())
        };
        Ok(Reply {
            status: response.status().as_u16(),
            location: header("location"),
            range: header("range"),
            body: response.body_mut().read_to_vec()?,
        })
    }

    fn token(&self) -> Result<String, Error> {
        let mut token = lock(&self.token);
        if token.is_empty() {
            let call = token_call(&self.endpoints, &self.config);
            let reply = self
                .request(call.method, &call.url, &call.headers, &call.body, None)
                .map_err(|error| DriveError::Request(error.to_string()))?;
            *token = access_token(reply.status, &reply.body)?;
        }
        Ok(token.clone())
    }

    /// One Drive API request: refresh on 401 once, back off on 429/5xx and connection errors.
    fn call(&self, call: &Call) -> Result<Reply, Error> {
        let mut refreshed = false;
        for attempt in 0..=RETRIES {
            let token = self.token()?;
            let reply = match self.request(
                call.method,
                &call.url,
                &call.headers,
                &call.body,
                Some(&token),
            ) {
                Ok(reply) => reply,
                Err(error) if attempt == RETRIES => {
                    return Err(DriveError::Request(error.to_string()).into())
                }
                Err(_) => {
                    thread::sleep(backoff(self.retry_base, attempt));
                    continue;
                }
            };
            match after_call(reply.status, attempt, refreshed) {
                Step::Done => return Ok(reply),
                Step::Refresh => {
                    let mut current = lock(&self.token);
                    if *current == token {
                        current.clear();
                    }
                    refreshed = true;
                }
                Step::Backoff => thread::sleep(backoff(self.retry_base, attempt)),
                Step::Fail => {
                    return Err(DriveError::Status {
                        method: call.method,
                        status: reply.status,
                        body: body_text(&reply.body),
                    }
                    .into())
                }
            }
        }
        Err(DriveError::Exhausted.into())
    }

    fn find(&self, name: &str, parent: &str, folder: bool) -> Result<Option<Found>, Error> {
        let reply = self.call(&find_call(&self.endpoints, name, parent, folder))?;
        Ok(first_file(&reply.body))
    }

    fn folder(&self, name: &str, parent: &str) -> Result<String, Error> {
        // shortcut: one lock serializes every folder lookup (Python locks per folder), split it if
        // lookups ever dominate. It is what makes parallel segments share one route folder.
        let mut folders = lock(&self.folders);
        let key = (parent.to_owned(), name.to_owned());
        if let Some(id) = folders.get(&key) {
            return Ok(id.clone());
        }
        let id = match self.find(name, parent, true)? {
            Some(found) => found.id,
            None => {
                let reply = self.call(&folder_call(&self.endpoints, name, parent))?;
                created_id(&reply.body).ok_or(DriveError::Reply("id"))?
            }
        };
        folders.insert(key, id.clone());
        Ok(id)
    }

    fn put(&self, session: &str, range: String, chunk: &[u8]) -> Option<Reply> {
        let headers = [
            ("Content-Range", range),
            ("Content-Type", "application/octet-stream".into()),
        ];
        // the session URL is the credential: no Authorization header
        self.request("PUT", session, &headers, chunk, None).ok()
    }

    /// Sends one file through an upload session; false when the session expired (404/410).
    fn send(
        &self,
        session: &str,
        path: &Path,
        name: &str,
        size: u64,
        observer: &mut Observer<'_>,
    ) -> Result<bool, Error> {
        let mut file = File::open(path)?;
        let mut buffer =
            vec![0; usize::try_from(size).map_or(self.chunk, |size| size.min(self.chunk))];
        let (mut offset, mut failures) = (0_u64, 0_u32);
        loop {
            observer.check()?;
            file.seek(SeekFrom::Start(offset))?;
            let length = read_chunk(&mut file, &mut buffer)?;
            let reply = self.put(
                session,
                content_range(offset, length, size),
                &buffer[..length],
            );
            let status = reply.as_ref().map(|reply| reply.status);
            match after_chunk(status, failures + 1) {
                ChunkStep::Complete => {
                    observer.progress(Progress {
                        filename: name,
                        sent: size,
                        size,
                        chunk: delta(size, offset),
                    })?;
                    return Ok(true);
                }
                ChunkStep::Resume => {
                    let sent = range_end(reply.as_ref().and_then(|reply| reply.range.as_deref()));
                    observer.progress(Progress {
                        filename: name,
                        sent,
                        size,
                        chunk: delta(sent, offset),
                    })?;
                    (offset, failures) = (sent, 0);
                }
                ChunkStep::Expired => return Ok(false),
                ChunkStep::Fail => {
                    let status = status.map_or_else(|| "None".into(), |status| status.to_string());
                    return Err(DriveError::Chunk(status).into());
                }
                ChunkStep::Retry => {
                    failures += 1;
                    thread::sleep(backoff(self.retry_base, failures - 1));
                    // ask where the server stands before resending
                    match self.put(session, content_range(0, 0, size), &[]) {
                        Some(reply) if matches!(reply.status, 200 | 201) => return Ok(true),
                        Some(reply) if reply.status == 308 => {
                            offset = range_end(reply.range.as_deref());
                        }
                        _ => {}
                    }
                }
            }
        }
    }

    /// Resumable upload of one file; a file with the same name and size already there is skipped.
    fn upload_file(
        &self,
        path: &Path,
        name: &str,
        parent: &str,
        observer: &mut Observer<'_>,
    ) -> Result<(), Error> {
        let size = fs::metadata(path)?.len();
        let existing = self.find(name, parent, false)?;
        if existing
            .as_ref()
            .is_some_and(|file| file.size == Some(size))
        {
            return observer.progress(Progress {
                filename: name,
                sent: size,
                size,
                chunk: 0,
            });
        }
        let existing = existing.map(|file| file.id);
        // a session URL can expire (404/410): start one new session
        for _ in 0..2 {
            let reply = self.call(&session_call(
                &self.endpoints,
                name,
                parent,
                existing.as_deref(),
                size,
            ))?;
            let session = reply.location.ok_or(DriveError::Reply("Location"))?;
            if self.send(&session, path, name, size, observer)? {
                return Ok(());
            }
        }
        Err(DriveError::Session(name.to_owned()).into())
    }

    /// Uploads the named files of one segment folder to openpilot/<route>/<segment>/.
    ///
    /// # Errors
    /// Returns token, request, chunk and cancellation failures; none of them carries a credential.
    pub fn upload_folder(
        &self,
        source: LocalFiles<'_>,
        route: &str,
        segment: &str,
        observer: &mut Observer<'_>,
    ) -> Result<bool, Error> {
        let root = self.folder(DRIVE_ROOT_FOLDER, "root")?;
        let route = self.folder(route, &root)?;
        let parent = self.folder(segment, &route)?;
        for name in source.names {
            self.upload_file(&source.folder.join(name), name, &parent, observer)?;
        }
        Ok(true)
    }
}
