use super::{
    queue::{Batch, Queue},
    target::{DEFAULT_ORIGIN, Target},
    transport::Client,
    webhook,
};
use crate::{dashcam::Dashcam, jobs::JobStore};
use carrot_platform::{
    Params,
    dashcam::{UploadPlan, UploadSegment},
    transfer::MAX_TMUX_BYTES,
};
use carrot_protocol::{ErrorCode, jobs::Job, upload::*};
use serde_json::{Value, json};
use sha2::{Digest, Sha256};
use std::{path::PathBuf, sync::Arc};

/// Secrets are host inputs. They are never read from the browser or job history.
pub struct UploadConfig {
    managed: Option<String>,
    token: Option<String>,
    webhook: Option<String>,
    local: bool,
}

impl UploadConfig {
    pub fn device() -> Self {
        let env = |key: &str| std::env::var(key).ok().filter(|v| !v.trim().is_empty());
        let token = env("CARROT_WEB_UPLOAD_TOKEN");
        let managed = env("CARROT_WEB_UPLOAD_URL")
            .or_else(|| token.as_ref().map(|_| DEFAULT_ORIGIN.to_owned()));
        Self {
            managed,
            token,
            webhook: webhook::device(),
            local: false,
        }
    }

    /// No environment overrides or credentials in the disposable test host.
    pub fn loopback(notification_port: Option<u16>) -> Self {
        Self {
            managed: None,
            token: None,
            webhook: notification_port.map(|port| format!("http://127.0.0.1:{port}/notify")),
            local: true,
        }
    }

    fn check_address(&self, address: &str) -> Result<(), ErrorCode> {
        if address.is_empty() {
            return Err(ErrorCode::InvalidRequest);
        }
        if self.local {
            let uri = address
                .parse::<axum::http::Uri>()
                .map_err(|_| ErrorCode::InvalidRequest)?;
            if uri.scheme_str() != Some("http")
                || uri.host() != Some("127.0.0.1")
                || uri.port_u16().is_none()
            {
                return Err(ErrorCode::Forbidden);
            }
        }
        Ok(())
    }

    pub(super) fn client(&self, address: &str, meta: Value) -> Result<Client, ErrorCode> {
        self.check_address(address)?;
        Client::new(address, self.token.as_deref(), meta).map_err(|_| ErrorCode::Unavailable)
    }

    pub(super) fn webhook(&self) -> Option<&str> {
        self.webhook.as_deref()
    }
}

#[derive(Clone)]
pub(crate) struct Uploads {
    root: Arc<PathBuf>,
    config: Arc<UploadConfig>,
    catalog: Option<Dashcam>,
    queue: Queue,
}

pub(super) fn describe(item: &UploadSegment) -> UploadSegmentInfo {
    UploadSegmentInfo {
        segment: item.segment.clone(),
        files: item.files.len(),
        bytes: item.files.iter().map(|file| file.size).sum(),
        names: item.files.iter().map(|file| file.name.clone()).collect(),
    }
}

/// What the receiver and the support channels are told about this device.
pub(crate) fn metadata(params: &Params) -> Value {
    let text = |name| params.system_text(name).ok().flatten().unwrap_or_default();
    let car = params
        .vehicle_profile()
        .1
        .map(|(_, name)| name)
        .filter(|s| !s.is_empty())
        .unwrap_or_else(|| "none".into());
    // The receiver also uses dongleId when filing a completed batch.
    let [dongle, serial] = params
        .upload_identifiers()
        .map(|value| value.filter(|id| Client::valid_id(id)).unwrap_or_default());
    let device = if dongle.is_empty() { &serial } else { &dongle };
    // The parameter also holds a timestamp, an offset and quotes.
    let date = text("GitCommitDate");
    let date: Vec<_> = date
        .trim_matches(['\'', '"'])
        .split_whitespace()
        .skip_while(|part| !part.contains('-'))
        .take(2)
        .collect();
    json!({
        "deviceId":device,
        "carName":car,"dongleId":dongle,"serial":serial,
        "branch":text("GitBranch"),"commit":text("GitCommit"),"commitDate":date.join(" ")
    })
}

impl Uploads {
    pub(crate) fn new(
        config: UploadConfig,
        root: PathBuf,
        jobs: JobStore,
        catalog: Option<Dashcam>,
    ) -> Self {
        Self {
            root: Arc::new(root),
            config: Arc::new(config),
            catalog,
            queue: Queue::new(jobs),
        }
    }
    pub(crate) fn can_send(&self) -> bool {
        self.catalog.is_some()
    }
    fn target(&self) -> Result<Target, ErrorCode> {
        Target::read(&self.root, self.config.managed.as_deref())
    }
    pub(crate) fn read(&self) -> Result<UploadTarget, ErrorCode> {
        Ok(self.target()?.info)
    }

    /// Display only the origin. The revision also binds the private base path.
    pub(crate) fn tmux_target(&self) -> Result<(String, String), ErrorCode> {
        let target = self.target()?;
        self.config.check_address(&target.address)?;
        Ok((target.info.origin, target.info.revision))
    }

    pub(crate) fn send_tmux(
        &self,
        request_id: u64,
        ticket: &str,
        expected_revision: &str,
        content: &[u8],
    ) -> Result<(), ErrorCode> {
        if content.is_empty() || content.len() > MAX_TMUX_BYTES {
            return Err(ErrorCode::InvalidRequest);
        }
        let target = self.target()?;
        if target.info.revision != expected_revision {
            return Err(ErrorCode::Conflict);
        }
        // The receiver requires a deviceId. Never attach dashcam metadata or
        // a stable device identifier to the masked diagnostic preview.
        let mut nonce = [0; 16];
        getrandom::fill(&mut nonce).map_err(|_| ErrorCode::Unavailable)?;
        let meta = json!({
            "deviceId": format!("web-{:032x}", u128::from_be_bytes(nonce)),
            "tmux_why": "tmux_send"
        });
        let client = self.config.client(&target.address, meta)?;
        self.queue
            .diagnostic(request_id, ticket, || client.send_tmux(content).is_ok())
    }

    pub(crate) fn save(&self, input: UploadChange) -> Result<UploadTarget, ErrorCode> {
        Ok(Target::save(
            &self.root,
            self.config.managed.as_deref(),
            &input.revision,
            &input.address,
        )?
        .info)
    }
    pub(crate) fn test(&self, input: UploadTest, params: Params) -> Result<(), ErrorCode> {
        let address = self.target()?.for_test(input.address.as_deref())?;
        self.config
            .client(&address, metadata(&params))?
            .test()
            .map_err(|_| ErrorCode::Unavailable)
    }
    pub(crate) async fn plan(&self, input: UploadSelection) -> Result<UploadPlan, ErrorCode> {
        let catalog = self.catalog.as_ref().ok_or(ErrorCode::Unavailable)?;
        let UploadSelection {
            route,
            revision,
            all,
            ids,
            recent,
            include_all,
        } = input;
        catalog
            .lookup(move |catalog| match (route, revision, all, ids, recent) {
                (Some(route), Some(revision), Some(all), Some(ids), None) => {
                    catalog.upload(&route, &revision, all, &ids, include_all)
                }
                (None, None, None, None, Some(limit)) => catalog.recent_upload(limit, include_all),
                _ => Err(carrot_platform::dashcam::Error::Invalid),
            })
            .await
    }

    fn bind(&self, plan: &UploadPlan) -> Result<(Target, String), ErrorCode> {
        let target = self.target()?;
        if target.address.is_empty() {
            return Err(ErrorCode::InvalidRequest);
        }
        let stamp = Sha256::new()
            .chain_update(&plan.stamp)
            .chain_update(&target.info.revision)
            .chain_update(&target.address)
            .finalize();
        Ok((target, format!("{stamp:x}")))
    }

    pub(crate) fn preview(&self, plan: UploadPlan) -> Result<UploadPreview, ErrorCode> {
        let (target, stamp) = self.bind(&plan)?;
        let mut file_counts = UploadFileCounts::default();
        let mut segments = Vec::with_capacity(plan.segments.len());
        for item in plan.segments {
            for file in &item.files {
                // The legacy catalog reports the first component as the kind, even for extras.
                let kind = file
                    .name
                    .split_once('.')
                    .map_or(file.name.as_str(), |(kind, _)| kind);
                if kind.eq_ignore_ascii_case("qcamera") {
                    file_counts.qcamera += 1;
                } else if kind.eq_ignore_ascii_case("rlog") {
                    file_counts.rlog += 1;
                } else {
                    file_counts.other += 1;
                }
            }
            segments.push(describe(&item));
        }
        Ok(UploadPreview {
            target: target.info.origin,
            stamp,
            file_counts,
            segments,
        })
    }

    pub(crate) fn start(
        &self,
        request: u64,
        key: &str,
        expected: &str,
        plan: UploadPlan,
        include_all: bool,
        params: Params,
    ) -> Result<Job, ErrorCode> {
        let (target, stamp) = self.bind(&plan)?;
        if expected != stamp {
            return Err(ErrorCode::Conflict);
        }
        let meta = metadata(&params);
        // Validate host policy and device identity before accepting any job.
        self.config.client(&target.address, meta.clone())?;
        let segments = plan
            .segments
            .into_iter()
            .filter(|s| !s.files.is_empty())
            .map(Arc::new)
            .collect();
        let identity = Sha256::new()
            .chain_update(stamp)
            .chain_update(meta.to_string())
            .finalize()
            .into();
        self.queue.submit(
            request,
            key,
            identity,
            Batch {
                config: self.config.clone(),
                include_all,
                meta,
                origin: target.info.origin,
                address: target.address,
                segments,
            },
        )
    }
    pub(crate) fn details(&self, id: &str) -> Result<UploadDetails, ErrorCode> {
        self.queue.details(id)
    }
    pub(crate) fn retry(&self, request: u64, id: &str, key: &str) -> Result<Job, ErrorCode> {
        self.queue.retry(request, id, key)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use carrot_platform::dashcam::Catalog;
    use std::fs;

    #[test]
    fn upload_identity_is_consistent_from_session_to_completion() {
        let root = std::env::temp_dir().join(format!("cw-identity-{}", getrandom::u64().unwrap()));
        let dir = root.join("d");
        fs::create_dir_all(&dir).unwrap();
        let params = Params::open(&root, "d").unwrap();
        fs::write(dir.join("HardwareSerial"), "TESTDEVICE01").unwrap();
        for id in ["UnregisteredDevice", "null", "bad/id", "123"] {
            fs::write(dir.join("DongleId"), id).unwrap();
            let meta = metadata(&params);
            assert_eq!(meta["deviceId"], "TESTDEVICE01");
            assert_eq!(meta["dongleId"], "");
        }
        fs::write(dir.join("DongleId"), "REGISTERED01").unwrap();
        let meta = metadata(&params);
        assert_eq!(meta["deviceId"], "REGISTERED01");
        assert_eq!(meta["dongleId"], meta["deviceId"]);
        assert_eq!(meta["commitDate"], "");
        fs::write(
            dir.join("GitCommitDate"),
            "'1767225600 2026-01-01 09:00:00 +0900'",
        )
        .unwrap();
        assert_eq!(metadata(&params)["commitDate"], "2026-01-01 09:00:00");
        fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn preview_counts_only_planned_files_and_preserves_segment_totals_and_stamp() {
        let root = std::env::temp_dir().join(format!("cw-preview-{}", getrandom::u64().unwrap()));
        let route = "0000000f--fffffffffe";
        let add = |index: u32, names: &[&str]| {
            let segment = root.join(format!("{route}--{index}"));
            fs::create_dir_all(&segment).unwrap();
            for name in names {
                fs::write(segment.join(name), b"ab").unwrap();
            }
        };
        add(
            0,
            &[
                "qcamera.ts",
                "qcamera.mp4",
                "rlog.zst",
                "RLOG.extra.dat",
                "qlog.zst",
                "qcamera2.ts",
                "blocked.py",
            ],
        );
        add(1, &["qcamera.ts", "fcamera.hevc"]);
        add(2, &["rlog"]);
        let uploads = Uploads::new(
            UploadConfig::loopback(None),
            root.clone(),
            JobStore::memory(),
            None,
        );
        let mut catalog = Catalog::new(root.clone());
        let revision = catalog.segments(route, 0, 1, false).unwrap().revision;
        for (include_all, counts, first_files) in [(false, (1, 2, 0), 2), (true, (2, 3, 2), 6)] {
            let plan = catalog
                .upload(route, &revision, true, &[], include_all)
                .unwrap();
            let (_, stamp) = uploads.bind(&plan).unwrap();
            let preview = uploads.preview(plan).unwrap();
            assert_eq!(preview.stamp, stamp);
            let kinds = preview.file_counts;
            assert_eq!((kinds.qcamera, kinds.rlog, kinds.other), counts);
            let totals: Vec<_> = preview
                .segments
                .iter()
                .map(|s| (s.files, s.bytes))
                .collect();
            assert_eq!(
                totals,
                [(first_files, first_files as u64 * 2), (0, 0), (1, 2)]
            );
            assert_eq!(preview.segments[0].names.len(), first_files);
            assert_eq!(preview.segments[2].names, ["rlog"]);
        }
        fs::remove_dir_all(root).unwrap();
    }
}
