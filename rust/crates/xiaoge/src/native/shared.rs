use super::{platform, Error};
use crate::{
    compute::ComputeMode,
    config::Config,
    service::{State, Stream},
    settings::Settings,
};
use openpilot_params::Params;
use std::{
    fs,
    path::PathBuf,
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc, Condvar, Mutex, MutexGuard,
    },
    time::Duration,
};

pub struct Shared {
    pub state: Mutex<State>,
    pub snapshot: Condvar,
    pub vasm_operation: Mutex<()>,
    pub params: Option<Params>,
    pub params_operation: Mutex<()>,
    pub config_path: PathBuf,
    pub running: AtomicBool,
}

impl Shared {
    pub fn state(&self) -> Result<MutexGuard<'_, State>, Error> {
        self.state
            .lock()
            .map_err(|_| Error::Contract("vision state poisoned"))
    }

    pub fn refresh(&self, force: bool) -> Result<(), Error> {
        let _parameters = self
            .params_operation
            .lock()
            .map_err(|_| Error::Contract("parameter operation poisoned"))?;
        let now = platform::monotonic()?;
        {
            let mut state = self.state()?;
            if !force && now - state.last_param_refresh < 1.0 {
                return Ok(());
            }
            state.last_param_refresh = now;
        }
        let settings = Settings::from_parameters(|name| match &self.params {
            Some(params) => match params.get(name) {
                Ok(value) => value,
                Err(error) => {
                    eprintln!("Xiaoge default {name} after parameter read failure: {error}");
                    None
                }
            },
            None => None,
        });
        let mode = self
            .params
            .as_ref()
            .and_then(|params| params.get("OnnxComputeMode").ok().flatten());
        // read_param_int(params, "OnnxBsdEnabled", 0) == 1: missing, empty or
        // unreadable means off.
        let bsd_enabled = self
            .params
            .as_ref()
            .and_then(|params| params.get("OnnxBsdEnabled").ok().flatten())
            .and_then(|bytes| String::from_utf8(bytes).ok())
            .and_then(|text| text.trim().parse::<i64>().ok())
            == Some(1);
        let recognizer_enabled = self
            .params
            .as_ref()
            .and_then(|params| params.get("OnnxCarrotRecognizer").ok().flatten())
            .and_then(|bytes| String::from_utf8(bytes).ok())
            .and_then(|text| text.trim().parse::<i64>().ok())
            == Some(1);
        let mut state = self.state()?;
        state.settings = settings;
        state.set_bsd_enabled(bsd_enabled);
        state.set_recognizer_enabled(recognizer_enabled);
        let prior = state.compute_mode;
        state.select_compute(ComputeMode::from_parameter(mode.as_deref()))?;
        if prior != state.compute_mode {
            state.compute_since_ns = platform::timestamp()?;
        }
        Ok(())
    }

    pub fn save_config(&self, value: &openpilot_logmessaged::JsonValue) -> Result<Config, Error> {
        let config = Config::normalize_json(value)?;
        let temporary = self.config_path.with_extension("tmp");
        let mut data = serde_json::to_vec(&config)?;
        data.push(b'\n');
        fs::write(&temporary, data)?;
        fs::rename(&temporary, &self.config_path)?;
        let _operation = self
            .vasm_operation
            .lock()
            .map_err(|_| Error::Contract("blindspot operation poisoned"))?;
        self.state()?.configure(config.clone())?;
        Ok(config)
    }

    pub fn clear_config(&self) -> Result<(), Error> {
        match fs::remove_file(&self.config_path) {
            Ok(()) => (),
            Err(error) if error.kind() == std::io::ErrorKind::NotFound => (),
            Err(error) => return Err(error.into()),
        }
        let _operation = self
            .vasm_operation
            .lock()
            .map_err(|_| Error::Contract("blindspot operation poisoned"))?;
        self.state()?.configure(Config::default())?;
        Ok(())
    }

    pub fn set_settings(&self, value: &openpilot_logmessaged::JsonValue) -> Result<(), Error> {
        let _parameters = self
            .params_operation
            .lock()
            .map_err(|_| Error::Contract("parameter operation poisoned"))?;
        let settings = self.state()?.settings.patch_json(value)?;
        let mode = value
            .get("computeMode")
            .map(|value| ComputeMode::from_json(&value))
            .transpose()?;
        // A compute-only request must not rewrite cached tuning values: another
        // settings client may have updated Params since the last refresh.
        // Requests using the legacy API retain their five-value write contract.
        let compute_only = mode.is_some()
            && [
                "threshold",
                "smoothingSeconds",
                "baseIntervalSeconds",
                "laneThreshold",
                "laneIntervalSeconds",
            ]
            .iter()
            .all(|name| value.get(name).is_none());
        if let Some(params) = self.params.as_ref().filter(|_| !compute_only) {
            for (name, value) in settings.parameters()? {
                params
                    .put(name, value.to_string().as_bytes())
                    .map_err(|_| crate::Error::Invalid("could not persist ONNX settings"))?;
            }
        }
        if let (Some(params), Some(mode)) = (&self.params, mode) {
            params
                .put("OnnxComputeMode", mode.value().to_string().as_bytes())
                .map_err(|_| crate::Error::Invalid("could not persist compute mode"))?;
        }
        let mut state = self.state()?;
        state.settings = settings;
        if let Some(mode) = mode {
            let prior = state.compute_mode;
            state.select_compute(mode)?;
            if prior != state.compute_mode {
                state.compute_since_ns = platform::timestamp()?;
            }
        }
        Ok(())
    }

    pub fn snapshot(&self, stream: Stream) -> Result<Option<Arc<[u8]>>, Error> {
        let mut state = self.state()?;
        let camera = &mut state.cameras[stream.index()];
        camera.snapshot_request = camera
            .snapshot_request
            .checked_add(1)
            .ok_or(Error::Contract("snapshot request overflow"))?;
        let request = camera.snapshot_request;
        let (state, _) = self
            .snapshot
            .wait_timeout_while(state, Duration::from_secs(5), |state| {
                state.cameras[stream.index()].snapshot_response < request
                    && self.running.load(Ordering::Acquire)
            })
            .map_err(|_| Error::Contract("snapshot state poisoned"))?;
        let camera = &state.cameras[stream.index()];
        Ok(if camera.snapshot_response >= request {
            camera.jpeg.clone()
        } else {
            None
        })
    }

    pub fn status(&self) -> Result<Vec<u8>, Error> {
        self.refresh(false)?;
        Ok(self
            .state()?
            .status(platform::monotonic()?, platform::timestamp()?)?
            .to_json()?
            .into_bytes())
    }

    pub fn shutdown(&self) {
        self.running.store(false, Ordering::Release);
        self.snapshot.notify_all();
    }
}
