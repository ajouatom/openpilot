//! A single FIFO per host keeps memory and outbound file reads bounded.
//! Only the job ledger survives a restart.
//! The receiver keeps a file only when it is whole, so a PUT is repeated, never resumed.
use super::{
    report::Report,
    service::{UploadConfig, describe},
    transport::{Client, Error},
    webhook,
};
use crate::jobs::{JobError, JobStore, Submission};
use carrot_platform::dashcam::UploadSegment;
use carrot_protocol::{
    ErrorCode,
    jobs::{Job, JobKind, JobStatus},
    upload::UploadDetails,
};
use serde_json::{Value, json};
use sha2::{Digest, Sha256};
use std::{
    collections::{HashMap, VecDeque},
    process::Command,
    sync::{Arc, Mutex},
    thread,
    time::{Duration, Instant},
};

mod rate;

/// Between two attempts. Tests do not wait in real time.
const PAUSE: Duration = Duration::from_millis(if cfg!(test) { 20 } else { 2_000 });
/// The longest wait for a network that is completely gone.
const OUTAGE: Duration = Duration::from_millis(if cfg!(test) { 1_000 } else { 300_000 });

#[derive(Clone)]
pub(super) struct Batch {
    pub config: Arc<UploadConfig>,
    pub address: String,
    pub origin: String,
    pub include_all: bool,
    pub meta: Value,
    pub segments: Vec<Arc<UploadSegment>>,
}

#[derive(Default)]
struct Progress {
    transfer: rate::Transfer,
    // Outcomes are appended in submission order. Missing entries were not attempted.
    confirmed: Vec<bool>,
    completed: Option<bool>,
    notified: Option<bool>,
    share_text: Option<String>,
    retry_key: Option<String>,
}

struct Attempt {
    batch: Batch,
    total_bytes: u64,
    progress: Mutex<Progress>,
}

#[derive(Default)]
struct State {
    records: HashMap<String, Arc<Attempt>>,
    pending: VecDeque<String>,
    draining: bool,
}

#[derive(Clone)]
pub(super) struct Queue {
    jobs: JobStore,
    state: Arc<Mutex<State>>,
}

fn code(error: JobError) -> ErrorCode {
    match error {
        JobError::NotFound => ErrorCode::NotFound,
        JobError::Conflict | JobError::InvalidTransition | JobError::NotCancelable => {
            ErrorCode::Conflict
        }
        _ => ErrorCode::Unavailable,
    }
}

impl Queue {
    pub(super) fn new(jobs: JobStore) -> Self {
        Self {
            jobs,
            state: Default::default(),
        }
    }

    /// A reviewed tmux capture is already in memory. Share the notification
    /// ledger but never persist console text, a destination or a transport session.
    pub(super) fn diagnostic(
        &self,
        request_id: u64,
        ticket: &str,
        send: impl FnOnce() -> bool,
    ) -> Result<(), ErrorCode> {
        let digest = Sha256::digest(ticket);
        let key = u64::from_be_bytes(*digest.first_chunk().expect("SHA-256 prefix"));
        let submitted = self
            .jobs
            .submit(Submission {
                request_id,
                key,
                kind: JobKind::Diagnostics,
                total: 1,
                cancelable: false,
            })
            .map_err(code)?;
        if !submitted.created {
            return Err(ErrorCode::Conflict);
        }
        let id = &submitted.job.job_id;
        if !send() {
            self.jobs.interrupt(id).map_err(code)?;
            return Err(ErrorCode::Unavailable);
        }
        self.jobs.finish(id, 1, 0).map_err(code)?;
        Ok(())
    }

    pub(super) fn submit(
        &self,
        request_id: u64,
        key: &str,
        identity: [u8; 32],
        batch: Batch,
    ) -> Result<Job, ErrorCode> {
        if key.len() != 16
            || !key.bytes().all(|b| b.is_ascii_hexdigit())
            || batch.segments.is_empty()
        {
            return Err(ErrorCode::InvalidRequest);
        }
        let key = u64::from_str_radix(key, 16).map_err(|_| ErrorCode::InvalidRequest)?;
        let total = batch
            .segments
            .len()
            .try_into()
            .map_err(|_| ErrorCode::InvalidRequest)?;
        let total_bytes = batch
            .segments
            .iter()
            .flat_map(|s| &s.files)
            .map(|f| f.size)
            .sum();
        let mut state = self.state.lock().map_err(|_| ErrorCode::Unavailable)?;
        let submitted = self
            .jobs
            .submit_bound(
                Submission {
                    request_id,
                    key,
                    kind: JobKind::LogUpload,
                    total,
                    cancelable: true,
                },
                identity,
            )
            .map_err(code)?;
        if submitted.created {
            let id = submitted.job.job_id.clone();
            // Evict descriptors along with the bounded ledger. A canceled queued
            // item never holds an open file or a transport session.
            let snapshot = self.jobs.snapshot().map_err(code)?;
            state
                .records
                .retain(|id, _| snapshot.jobs.iter().any(|job| &job.job_id == id));
            state.pending.retain(|id| {
                snapshot
                    .jobs
                    .iter()
                    .any(|job| &job.job_id == id && job.status == JobStatus::Queued)
            });
            state.records.insert(
                id.clone(),
                Arc::new(Attempt {
                    batch,
                    total_bytes,
                    progress: Mutex::default(),
                }),
            );
            state.pending.push_back(id);
            if !state.draining {
                state.draining = true;
                let queue = self.clone();
                tokio::task::spawn_blocking(move || queue.drain());
            }
        }
        Ok(submitted.job)
    }

    fn record(&self, id: &str) -> Result<(Arc<Attempt>, Job), ErrorCode> {
        let state = self.state.lock().map_err(|_| ErrorCode::Unavailable)?;
        let item = state.records.get(id).cloned().ok_or(ErrorCode::NotFound)?;
        Ok((item, self.jobs.get(id).map_err(code)?))
    }

    pub(super) fn details(&self, id: &str) -> Result<UploadDetails, ErrorCode> {
        let (attempt, job) = self.record(id)?;
        let progress = attempt
            .progress
            .lock()
            .map_err(|_| ErrorCode::Unavailable)?;
        let failed = attempt
            .batch
            .segments
            .iter()
            .zip(&progress.confirmed)
            .filter(|(_, ok)| !**ok)
            .map(|(segment, _)| segment.segment.clone())
            .collect();
        Ok(UploadDetails {
            retryable: !job.status.is_active()
                && job.succeeded < job.total
                && progress.retry_key.is_none(),
            bytes_per_second: match job.status {
                JobStatus::Running => progress.transfer.bytes_per_second(Instant::now()),
                _ => None,
            },
            job,
            bytes: progress.transfer.bytes(),
            total_bytes: attempt.total_bytes,
            failed,
            completed: progress.completed,
            notified: progress.notified,
            share_text: progress.share_text.clone(),
            target: attempt.batch.origin.clone(),
            include_all: attempt.batch.include_all,
            segments: attempt.batch.segments.iter().map(|s| describe(s)).collect(),
        })
    }

    pub(super) fn retry(&self, request: u64, id: &str, key: &str) -> Result<Job, ErrorCode> {
        let (attempt, job) = self.record(id)?;
        if job.status.is_active() || job.succeeded == job.total {
            return Err(ErrorCode::Conflict);
        }
        let mut batch = attempt.batch.clone();
        let mut index = 0;
        let mut outcomes = attempt
            .progress
            .lock()
            .map_err(|_| ErrorCode::Unavailable)?;
        // Keep the admission and reservation atomic across tabs. Replays of the
        // original request still resolve to the same job in the shared ledger.
        if outcomes
            .retry_key
            .as_ref()
            .is_some_and(|old| !old.eq_ignore_ascii_case(key))
        {
            return Err(ErrorCode::Conflict);
        }
        batch.segments.retain(|_| {
            let keep = outcomes.confirmed.get(index) != Some(&true);
            index += 1;
            keep
        });
        let identity = Sha256::digest(format!("retry:{id}")).into();
        let job = self.submit(request, key, identity, batch)?;
        outcomes.retry_key = Some(key.to_owned());
        Ok(job)
    }

    fn drain(&self) {
        loop {
            let (id, attempt) = {
                let Ok(mut state) = self.state.lock() else {
                    return;
                };
                let Some(id) = state.pending.pop_front() else {
                    state.draining = false;
                    return;
                };
                let Some(attempt) = state.records.get(&id).cloned() else {
                    continue;
                };
                (id, attempt)
            };
            if self.jobs.start_bound(&id).is_ok() && attempt.run(&self.jobs, &id).is_err() {
                // Never leave a stopped worker marked running after a ledger write error.
                let _ = self.jobs.interrupt(&id);
            }
        }
    }
}

/// One batch's receiver, across short drops, outages and address changes.
struct Link<'a> {
    client: Client,
    active: &'a dyn Fn() -> bool,
    /// Even a new session was refused, so another one would not help.
    refused: bool,
    /// The network stayed away for the whole limit. Send nothing more.
    lost: bool,
}

impl Link<'_> {
    /// Try once more after a failure that can pass. An answered request that
    /// failed is only repeated if `repeat` is set.
    fn send(
        &mut self,
        repeat: bool,
        mut request: impl FnMut(&mut Client) -> Result<(), Error>,
    ) -> bool {
        if self.lost {
            return false;
        }
        let mut result = request(&mut self.client);
        let again = match result {
            Ok(()) | Err(Error::Canceled | Error::Source) => false,
            Err(Error::Refused) => !self.refused && self.renew(),
            Err(Error::Offline) => self.wait(),
            Err(Error::Transport | Error::Receipt) => repeat && self.pause(),
        };
        if again {
            result = request(&mut self.client);
        }
        match result {
            Ok(()) => self.refused = false,
            Err(Error::Refused) => self.refused = true,
            Err(_) => {}
        }
        result.is_ok()
    }

    fn renew(&mut self) -> bool {
        match self.client.renew() {
            // The address can change once more while the session is requested.
            Err(Error::Offline) => self.wait(),
            result => result.is_ok(),
        }
    }

    /// Stop early when the job is canceled.
    fn pause(&self) -> bool {
        let until = Instant::now() + PAUSE;
        while (self.active)() {
            let left = until.saturating_duration_since(Instant::now());
            if left.is_zero() {
                return true;
            }
            thread::sleep(left.min(Duration::from_millis(100)));
        }
        false
    }

    fn wait(&mut self) -> bool {
        let since = Instant::now();
        while self.pause() {
            if self.client.reachable() {
                // The old session belongs to the address before the outage.
                // If no new one is issued, the next request reports why.
                let _ = self.client.renew();
                return true;
            }
            if since.elapsed() >= OUTAGE {
                self.lost = true;
                return false;
            }
        }
        false
    }
}

impl Attempt {
    fn record(&self, bytes: u64) {
        if let Ok(mut progress) = self.progress.lock() {
            progress.transfer.record(Instant::now(), bytes);
        }
    }

    fn run(&self, jobs: &JobStore, id: &str) -> Result<Job, JobError> {
        let active = || {
            jobs.get(id)
                .is_ok_and(|job| job.status == JobStatus::Running)
        };
        let batch = &self.batch;
        if !active() {
            return jobs.confirm_cancel(id);
        }
        let client = batch.config.client(&batch.address, batch.meta.clone());
        let mut link = client.ok().map(|client| Link {
            client,
            active: &active,
            refused: false,
            lost: false,
        });
        let ready = link
            .as_mut()
            .is_some_and(|link| link.send(false, Client::start));
        let mut succeeded = 0;
        let mut failed = 0;
        let mut sent = 0;
        let mut results = Vec::new();
        for segment in &batch.segments {
            if !active() {
                return jobs.confirm_cancel(id);
            }
            let ok = ready
                && link
                    .as_mut()
                    .is_some_and(|link| self.send_segment(link, segment, &mut sent));
            // A positive receipt wins a race with cancellation of this file.
            if !ok && !active() {
                return jobs.confirm_cancel(id);
            }
            if ok {
                succeeded += 1;
            } else {
                failed += 1;
            }
            self.progress
                .lock()
                .map_err(|_| JobError::Unavailable)?
                .confirmed
                .push(ok);
            jobs.progress(id, succeeded, failed)?;
            let (route, index) = segment.segment.rsplit_once("--").unwrap_or_default();
            results.push(json!({"segment":segment.segment,"route":route,"segmentIndex":index.parse::<u32>().ok(),"ok":ok}));
        }
        if ready
            && active()
            && let Some(mut link) = link
        {
            let total = succeeded + failed;
            let payload = json!({"ok":failed==0,"uploaded":succeeded,"total":total,"target":"web",
                "deviceId":batch.meta["deviceId"],"meta":batch.meta,"results":results});
            let completed = link.send(false, |client| client.complete(&payload));
            let report = {
                let mut progress = self.progress.lock().map_err(|_| JobError::Unavailable)?;
                let names = batch.segments.iter().map(|item| item.segment.clone());
                let report = Report {
                    address: batch.address.clone(),
                    meta: batch.meta.clone(),
                    time: local_time(),
                    results: names.zip(progress.confirmed.iter().copied()).collect(),
                };
                progress.completed = Some(completed);
                progress.share_text = Some(report.text(usize::MAX));
                report
            };
            if active()
                && let Some(url) = batch.config.webhook()
            {
                let notified = webhook::send(url, &report);
                self.progress
                    .lock()
                    .map_err(|_| JobError::Unavailable)?
                    .notified = Some(notified);
            }
        }
        jobs.finish(id, succeeded, failed)
    }

    fn send_segment(&self, link: &mut Link<'_>, segment: &UploadSegment, sent: &mut u64) -> bool {
        let active = link.active;
        for file in &segment.files {
            let base = *sent;
            let ok = link.send(true, |client| {
                let result = client.send(&segment.segment, file, |bytes| {
                    if !active() {
                        return false;
                    }
                    *sent = base + bytes.min(file.size);
                    self.record(*sent);
                    true
                });
                if result.is_err() {
                    // Nothing was confirmed, so nothing counts as sent.
                    *sent = base;
                    self.record(base);
                }
                result
            });
            if !ok {
                return false;
            }
        }
        true
    }
}

/// As the device's own clock shows it. Rust has no time zones of its own.
pub(crate) fn local_time() -> String {
    Command::new("/usr/bin/date")
        .arg("+%Y-%m-%d %H:%M:%S")
        .output()
        .ok()
        .and_then(|output| String::from_utf8(output.stdout).ok())
        .map(|text| text.trim().to_owned())
        .unwrap_or_default()
}

#[cfg(test)]
mod tests;
