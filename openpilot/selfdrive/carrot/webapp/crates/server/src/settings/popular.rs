//! One fleet response covers every setting for one vehicle. Only explicit
//! refresh can submit a snapshot, and only when the host enabled collection.
mod context;
mod distribution;

use carrot_platform::{Params, VehicleContext};
use carrot_protocol::{ErrorCode, popular::*};
use context::Context;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

const RECHECK: Duration = Duration::from_secs(60);
const REQUEST_TIMEOUT: Duration = Duration::from_secs(4);

/// Endpoints are supplied by the host, never taken from browser requests.
pub struct PopularConfig {
    pub popular_url: String,
    pub snapshot_url: Option<String>,
    pub access_headers: Option<(String, String)>,
}

struct Cached {
    car: String,
    vehicle: VehicleContext,
    checked: Instant,
    manual: bool,
    data: PopularValues,
}

pub(crate) struct Service {
    config: PopularConfig,
    agent: ureq::Agent,
    cached: Option<Cached>,
}

impl Service {
    pub(crate) fn new(config: PopularConfig) -> Self {
        let agent = ureq::Agent::config_builder()
            .user_agent("openpilot-carrot-param-value/1")
            .timeout_global(Some(REQUEST_TIMEOUT))
            .max_redirects(0)
            .proxy(None)
            .build()
            .into();
        Self {
            config,
            agent,
            cached: None,
        }
    }

    fn headers<B>(&self, req: ureq::RequestBuilder<B>) -> ureq::RequestBuilder<B> {
        match &self.config.access_headers {
            Some((id, secret)) => req
                .header("CF-Access-Client-Id", id.as_str())
                .header("CF-Access-Client-Secret", secret.as_str()),
            None => req,
        }
    }

    fn send(&self, url: &str, ctx: &Context) -> Option<bool> {
        let body = serde_json::to_vec(ctx.upload.as_ref()?).ok()?;
        let mut res = self
            .headers(self.agent.post(url))
            .header("Content-Type", "application/json")
            .send(&body)
            .ok()?;
        if !res.status().is_success() {
            return None;
        }
        // The aggregator can return 202 with accepted=false.
        let reply: serde_json::Value = serde_json::from_slice(
            &res.body_mut()
                .with_config()
                .limit(16 * 1024)
                .read_to_vec()
                .ok()?,
        )
        .ok()?;
        Some(reply["ok"] == true && reply["accepted"] == true)
    }

    fn download(&self, ctx: &Context) -> Option<PopularValues> {
        let mut res = self
            .headers(self.agent.get(&self.config.popular_url))
            .query("car_key_type", "CarSelected3")
            .query("car_key", &ctx.car)
            .query("settings_hash", &ctx.hash)
            .call()
            .ok()?;
        if !res.status().is_success() {
            return None;
        }
        let bytes = res
            .body_mut()
            .with_config()
            .limit(2 * 1024 * 1024)
            .read_to_vec()
            .ok()?;
        Some(PopularValues {
            status: PopularStatus::Ready,
            fetched_at: SystemTime::now().duration_since(UNIX_EPOCH).ok()?.as_secs(),
            popular_values: distribution::decode(&bytes, ctx)?,
            upload: self.idle(),
        })
    }

    fn idle(&self) -> PopularUpload {
        if self.config.snapshot_url.is_some() {
            PopularUpload::NotRequested
        } else {
            PopularUpload::Disabled
        }
    }

    fn empty(&self, status: PopularStatus) -> PopularValues {
        PopularValues {
            status,
            fetched_at: 0,
            popular_values: Default::default(),
            upload: self.idle(),
        }
    }

    pub(crate) fn load(
        &mut self,
        params: &Params,
        manual: bool,
        requested: Instant,
        parked: impl Fn() -> bool,
    ) -> Result<PopularValues, ErrorCode> {
        let Some(car) = params.popular_car() else {
            self.cached = None;
            return Ok(self.empty(PopularStatus::NoVehicle));
        };
        let vehicle = params.vehicle_context();
        if let Some(entry) = &self.cached {
            if entry.car != car || entry.vehicle != vehicle {
                self.cached = None;
            } else if (!manual && entry.checked.elapsed() < RECHECK)
                || (manual && entry.manual && entry.checked >= requested)
            {
                let mut data = entry.data.clone();
                if !manual {
                    data.upload = self.idle();
                }
                return Ok(data);
            }
        }

        let collect = manual && self.config.snapshot_url.is_some();
        let ctx = context::read(params, collect).ok_or(ErrorCode::Unavailable)?;
        let matches =
            || params.popular_car().as_ref() == Some(&car) && params.vehicle_context() == vehicle;
        if ctx.car != car || !matches() {
            return Err(ErrorCode::Conflict);
        }
        let upload = if let Some(url) = self.config.snapshot_url.as_deref().filter(|_| manual) {
            if !parked() {
                return Err(ErrorCode::Forbidden);
            }
            if self.send(url, &ctx) == Some(true) {
                PopularUpload::Uploaded
            } else {
                PopularUpload::Failed
            }
        } else {
            self.idle()
        };

        // A failed upload must not prevent a read. Never reuse data for another car.
        let mut data = self.download(&ctx).unwrap_or_else(|| {
            if let Some(old) = self.cached.take().filter(|c| c.data.fetched_at > 0) {
                PopularValues {
                    status: PopularStatus::Stale,
                    ..old.data
                }
            } else {
                self.empty(PopularStatus::Unavailable)
            }
        });
        if !matches() {
            self.cached = None;
            return Err(ErrorCode::Conflict);
        }
        data.upload = upload;
        self.cached = Some(Cached {
            car,
            vehicle,
            checked: Instant::now(),
            manual,
            data: data.clone(),
        });
        Ok(data)
    }
}
