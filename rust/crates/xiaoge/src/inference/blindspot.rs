use super::{session::Session, Error, Geometry};
use crate::{
    compute::BsdTarget,
    remote::{BsdReply, Remote},
};
use crate::{
    config::Config,
    nv12::Frame,
    settings::Settings,
    vasm,
    vision::{Blindspot, Detection, Side},
};
use openpilot_opencv_runtime::Dimensions;
use std::{
    path::{Path, PathBuf},
    time::Instant,
};

struct Jetson {
    path: PathBuf,
    remote: Remote,
    epoch: u64,
    cpu_on_busy: bool,
    effective: &'static str,
    elapsed_ms: f64,
}

pub struct BlindspotModel {
    net: Option<Session>,
    jetson: Option<Jetson>,
    error: String,
    config: Config,
    geometry: Option<Geometry>,
    state: Blindspot,
}

impl BlindspotModel {
    pub fn for_target(path: &Path, config: Config, target: BsdTarget) -> Self {
        let BsdTarget::Jetson { epoch, cpu_on_busy } = target else {
            return Self::load(path, config);
        };
        let mut model = Self::unloaded(config);
        if !path.is_file() {
            model.error = "visual BSD model missing".into();
            return model;
        }
        // No OpenCV DNN load or forward on the comma in Jetson-only mode.
        model.error.clear();
        model.jetson = Some(Jetson {
            path: path.to_owned(),
            remote: Remote::default(),
            epoch,
            cpu_on_busy,
            effective: "waiting",
            elapsed_ms: 0.0,
        });
        model
    }

    pub fn set_compute_mode(&mut self, mode: crate::compute::ComputeMode, generation: u64) {
        if self
            .net
            .as_mut()
            .is_some_and(|net| net.set_mode(mode, generation))
        {
            self.reset();
        }
    }

    pub fn load(path: &Path, config: Config) -> Self {
        let (net, error) = if path.is_file() {
            match Session::load(path) {
                Ok(net) => (Some(net), String::new()),
                Err(error) => (None, format!("could not load model: {error}")),
            }
        } else {
            (None, format!("model missing: {}", path.display()))
        };
        Self {
            net,
            jetson: None,
            error,
            config,
            geometry: None,
            state: Blindspot::default(),
        }
    }

    /// carrot's `VASMInference.unload`: the network is dropped while
    /// `OnnxBsdEnabled` is off; the configured polygons are kept.
    pub fn unloaded(config: Config) -> Self {
        Self {
            net: None,
            jetson: None,
            error: "visual BSD disabled or awaiting Jetson".to_owned(),
            config,
            geometry: None,
            state: Blindspot::default(),
        }
    }
    /// Scores, latched sides and confidences back to zero.
    pub fn reset(&mut self) {
        self.state = Blindspot::default();
    }

    pub fn loaded(&self) -> bool {
        self.jetson.is_some() || self.net.as_ref().is_some_and(Session::loaded)
    }
    pub fn error(&self) -> &str {
        self.net
            .as_ref()
            .filter(|net| !net.loaded())
            .map_or(&self.error, Session::error)
    }
    pub fn compute_status(&self) -> serde_json::Value {
        if let Some(j) = &self.jetson {
            return serde_json::json!({"mode":1,"effective_backend":j.effective,
                "cpu_on_busy":j.cpu_on_busy,"jetson":j.remote.status()});
        }
        self.net.as_ref().map_or_else(
            || serde_json::json!({"loaded":false,"error":self.error}),
            Session::status,
        )
    }
    pub fn compute_timing(&self) -> serde_json::Value {
        if let Some(j) = &self.jetson {
            return serde_json::json!({"primary_ms":j.elapsed_ms});
        }
        self.net.as_ref().map_or(serde_json::Value::Null, |net| {
            serde_json::to_value(&net.timing).unwrap_or(serde_json::Value::Null)
        })
    }

    pub fn configured(&self, side: Side) -> bool {
        match side {
            Side::Left => self.config.poly_left.len() >= 3,
            Side::Right => self.config.poly_right.len() >= 3,
        }
    }
    pub fn clear_side(&mut self, side: Side) {
        self.state.clear_side(side);
    }
    pub fn side(&self, side: Side) -> &Detection {
        self.state.side(side)
    }

    pub fn load_config(&mut self, config: Config) {
        self.config = config;
        self.geometry = None;
        self.state = Blindspot::default();
    }

    fn confidence(
        &mut self,
        frame: &Frame<'_>,
        side: Side,
        threshold: f64,
        expires_ns: u64,
    ) -> Result<f64, Error> {
        let layout = frame.layout();
        let dimensions = Dimensions::new(
            u32::try_from(layout.width).map_err(|_| Error::Contract("frame width overflow"))?,
            u32::try_from(layout.height).map_err(|_| Error::Contract("frame height overflow"))?,
        )?;
        if self
            .geometry
            .as_ref()
            .is_none_or(|geometry| geometry.dimensions() != dimensions)
        {
            self.geometry = Some(Geometry::new(&self.config, dimensions)?);
        }
        let geometry = self
            .geometry
            .as_ref()
            .ok_or(Error::Contract("blindspot geometry missing"))?;
        let Some(tensor) = geometry.tensor(frame, side)? else {
            return Err(Error::Contract("blindspot region unavailable"));
        };
        if let Some(j) = &mut self.jetson {
            let started = Instant::now();
            j.effective = "waiting";
            let reply =
                j.remote
                    .run_bsd(&j.path, tensor.view(), j.epoch, j.cpu_on_busy, expires_ns);
            j.elapsed_ms = started.elapsed().as_secs_f64() * 1000.0;
            match reply {
                Ok(BsdReply::Detection(score)) => {
                    j.effective = "jetson";
                    return Ok(score);
                }
                Ok(BsdReply::CpuOnBusy) if j.cpu_on_busy => {
                    if self.net.is_none() {
                        self.net = Some(Session::load(&j.path)?);
                    }
                    if j.remote.jetson_epoch() != Some(j.epoch)
                        || !crate::native::platform::timestamp().is_ok_and(|now| now < expires_ns)
                    {
                        return Err(Error::Contract("Jetson lost before CPU fallback"));
                    }
                    j.effective = "cpu_on_busy";
                }
                _ => return Err(Error::Contract("no fresh Jetson BSD result")),
            }
        }
        let net = self
            .net
            .as_mut()
            .ok_or(Error::Contract("visual BSD disabled"))?;
        let names = net.output_names()?;
        let outputs = net.forward(tensor.view(), &names)?;
        let output = outputs
            .first()
            .ok_or(Error::Contract("blindspot model output missing"))?
            .view();
        let confidence = vasm::confidence(output.shape(), output.values())?;
        if !(0.0..=1.0).contains(&confidence) {
            return Err(Error::Contract("invalid local BSD confidence"));
        }
        if let Some(j) = &mut self.jetson {
            if j.remote.jetson_epoch() != Some(j.epoch) {
                return Err(Error::Contract("Jetson lost during CPU fallback"));
            }
        }
        if let Some(shadow) = net.take_shadow() {
            let started = std::time::Instant::now();
            let cpu_started = super::session::cpu_seconds();
            match shadow
                .first()
                .ok_or(Error::Contract("comparison output missing"))
                .and_then(|tensor| {
                    Ok(vasm::confidence(
                        tensor.view().shape(),
                        tensor.view().values(),
                    )?)
                }) {
                Ok(cpu) => net.decoded(
                    serde_json::json!({"confidence":cpu,"above_threshold":cpu>=threshold,"smoothing_compared":false}),
                    serde_json::json!({"confidence":confidence,"above_threshold":confidence>=threshold,"smoothing_compared":false}),
                    (cpu>=threshold) == (confidence>=threshold),
                ),
                Err(error) => net.comparison_error(error.to_string()),
            }
            net.add_comparison_cost(
                started.elapsed().as_secs_f64() * 1000.0,
                (super::session::cpu_seconds() - cpu_started) * 1000.0,
            );
        }
        Ok(confidence)
    }

    pub fn update(
        &mut self,
        frame: &Frame<'_>,
        side: Side,
        settings: &Settings,
        dt: f64,
        expires_ns: u64,
    ) -> Result<(), Error> {
        if let Some(net) = &mut self.net {
            net.begin_frame();
        }
        let confidence = self.confidence(frame, side, settings.threshold, expires_ns)?;
        self.state.update(
            side,
            confidence,
            settings.threshold,
            settings.smoothing_seconds,
            dt,
        );
        Ok(())
    }
}
