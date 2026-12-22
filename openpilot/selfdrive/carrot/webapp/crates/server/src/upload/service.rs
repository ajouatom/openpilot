use super::{
    queue::{Batch, Queue},
    target::{DEFAULT_ORIGIN, Target},
    transport::Client,
};
use crate::{dashcam::Dashcam, jobs::JobStore};
use carrot_platform::{Params, dashcam::UploadPlan, transfer::MAX_TMUX_BYTES};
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
        let webhook = env("CARROT_DISCORD_WEBHOOK_URL")
            .or_else(|| env("DISCORD_WEBHOOK_URL"))
            .filter(|url| crate::camera::ReportTarget::discord(url).is_some());
        Self {
            managed,
            token,
            webhook,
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

fn metadata(params: &Params) -> Value {
    let text = |name| params.system_text(name).ok().flatten().unwrap_or_default();
    let car = params
        .vehicle_profile()
        .1
        .map(|(_, name)| name)
        .filter(|s| !s.is_empty())
        .unwrap_or_else(|| "none".into());
    json!({
        "deviceId":params.popular_device_id().unwrap_or_default(),
        "carName":car,"dongleId":text("DongleId"),"serial":text("HardwareSerial"),
        "branch":text("GitBranch"),"commit":text("GitCommit"),"commitDate":text("GitCommitDate")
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
        let segments = plan
            .segments
            .into_iter()
            .map(|item| UploadSegmentInfo {
                segment: item.segment,
                files: item.files.len(),
                bytes: item.files.iter().map(|file| file.size).sum(),
            })
            .collect();
        Ok(UploadPreview {
            target: target.info.origin,
            stamp,
            segments,
        })
    }

    pub(crate) fn start(
        &self,
        request: u64,
        key: &str,
        expected: &str,
        plan: UploadPlan,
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
