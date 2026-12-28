//! Assemble the system overview without reading or modifying stock controls.
mod modem;

use crate::{settings::network::NetworkSource, telemetry::Telemetry};
use carrot_platform::{Params, ReadError, SystemFiles};
use carrot_protocol::{
    stream::{Reading, StateTopic},
    system::{DiagnosticState, SystemRuntime, SystemSnapshot},
};
use std::{path::Path, sync::Arc};

#[derive(Clone)]
pub struct SystemSource(Arc<Host>);

struct Host {
    files: SystemFiles,
    modem: modem::ModemSource,
}

impl SystemSource {
    /// Only a device host opts into kernel and modem reads. Paths are host config.
    pub fn new(root: &Path, models: &Path, catalog: &Path) -> Self {
        Self(Arc::new(Host {
            files: SystemFiles::new(root, models, catalog),
            modem: modem::ModemSource::new(root),
        }))
    }

    pub(crate) fn device_type(&self) -> Result<String, ReadError> {
        self.0.files.device_type()
    }

    /// Shares the modem cache with the overview. Absence and failure are both unknown here.
    pub(crate) fn sim_state(&self) -> Option<String> {
        let mut data = SystemSnapshot::default();
        data.identity.device_type = self.device_type().ok();
        self.0.modem.populate(&mut data);
        data.connectivity.sim_state
    }
}

fn read<T>(failed: &mut Vec<String>, field: &str, result: Result<T, ReadError>) -> Option<T> {
    match result {
        Ok(value) => Some(value),
        Err(ReadError::MissingFile | ReadError::MissingKey) => None,
        Err(_) => {
            failed.push(field.to_owned());
            None
        }
    }
}

/// The external model or the comma's own. A loading GPU already counts.
fn boot_model(params: &Params, files: &SystemFiles) -> Result<Option<String>, ReadError> {
    let flag = |name| params.setting_int(name).ok().map(|value| value == 1);
    let gpu = match (flag("UsbGpuActive"), flag("UsbGpuLoading")) {
        (Some(true), _) | (_, Some(true)) => Some(true),
        (active, _) => active,
    };
    if files.external_model(gpu) {
        files.boot_model()
    } else {
        Ok(Some(params.internal_model_name()))
    }
}

pub(crate) fn snapshot(
    params: &Params,
    data_root: Option<&Path>,
    host: Option<&SystemSource>,
    network: Option<&NetworkSource>,
    telemetry: &Telemetry,
) -> SystemSnapshot {
    let mut data = SystemSnapshot::default();
    let errors = &mut data.failed_fields;
    let mut param = |field, key| read(errors, field, params.system_text(key)).flatten();
    data.identity.dongle_id = param("dongle_id", "DongleId");
    data.identity.hardware_serial = param("hardware_serial", "HardwareSerial");
    data.identity.position = param("position", "DevicePosition");
    data.software.version = param("version", "Version");
    data.software.branch = param("branch", "GitBranch");
    data.software.commit = param("commit", "GitCommit");
    data.software.commit_date = param("commit_date", "GitCommitDate");
    if let Some(root) = data_root {
        data.software.last_update =
            read(errors, "last_update", SystemFiles::last_update(root)).flatten();
    }
    if let Some(SystemSource(host)) = host {
        let files = &host.files;
        data.identity.device_type = read(errors, "device_type", files.device_type());
        if data.identity.hardware_serial.is_none()
            && !errors.iter().any(|name| name == "hardware_serial")
        {
            data.identity.hardware_serial =
                read(errors, "hardware_serial", files.serial()).flatten();
        }
        data.runtime.uptime_seconds = read(errors, "uptime_seconds", files.uptime_seconds());
        data.runtime.boot_time = read(errors, "boot_time", files.boot_time());
        data.software.model = read(errors, "model", boot_model(params, files)).flatten();
    }
    if let Some(network) = network {
        data.connectivity.ipv4 = read(errors, "ipv4", network.address()).flatten();
    }
    if let Some(SystemSource(host)) = host {
        host.modem.populate(&mut data);
    }

    // Sample after all potentially blocking host reads. Share the WS expiry clock.
    diagnostics(telemetry, &mut data.runtime, &mut data.identity.device_type);
    data
}

/// Build the support summary at the source. It never reads the modem, network,
/// hardware identifiers, settings, console or tmux history.
pub(crate) fn report(
    params: &Params,
    host: Option<&SystemSource>,
    telemetry: &Telemetry,
) -> Result<carrot_protocol::diagnostics::DiagnosticDocument, carrot_protocol::ErrorCode> {
    let mut lines = Vec::new();
    for (field, key) in [
        ("version", "Version"),
        ("branch", "GitBranch"),
        ("commit", "GitCommit"),
    ] {
        if let Ok(Some(value)) = params.system_text(key) {
            let text = if key == "GitCommit" && value.bytes().all(|b| b.is_ascii_hexdigit()) {
                value.chars().take(9).collect()
            } else {
                crate::diagnostics::masked(&value)
            };
            lines.push(format!("{field}: {text}"));
        }
    }
    let mut runtime = SystemRuntime::default();
    if let Some(SystemSource(host)) = host {
        if let Ok(Some(model)) = boot_model(params, &host.files) {
            lines.push(format!("model: {}", crate::diagnostics::masked(&model)));
        }
        runtime.uptime_seconds = host.files.uptime_seconds().ok();
    }
    diagnostics(telemetry, &mut runtime, &mut None);
    if let Some(seconds) = runtime.uptime_seconds {
        lines.push(format!("uptime_s: {seconds}"));
    }
    if let Some(temp) = runtime.cpu_temp_c {
        lines.push(format!("cpu_temp_c: {temp:.1}"));
    }
    if let Some(percent) = runtime.memory_usage_percent {
        lines.push(format!("memory_used_pct: {percent}"));
    }
    if let Some(percent) = runtime.free_space_percent {
        lines.push(format!("disk_free_pct: {percent:.1}"));
    }
    if lines.is_empty() {
        return Err(carrot_protocol::ErrorCode::Unavailable);
    }
    Ok(carrot_protocol::diagnostics::DiagnosticDocument {
        content: lines.join("\n"),
    })
}

fn diagnostics(
    telemetry: &Telemetry,
    runtime: &mut SystemRuntime,
    device_type: &mut Option<String>,
) {
    let Some(sample) = telemetry
        .snapshot(&[StateTopic::DeviceState], &mut Default::default(), true)
        .and_then(|mut samples| samples.pop())
    else {
        return;
    };
    if sample.stale {
        runtime.state = DiagnosticState::Stale;
    } else if let Some(Reading::Device {
        cpu_temp_c,
        memory_usage_percent,
        free_space_percent,
        device_type: name,
        ..
    }) = sample.payload
    {
        runtime.state = DiagnosticState::Live;
        runtime.memory_usage_percent = memory_usage_percent.filter(|v| (0..=100).contains(v));
        runtime.free_space_percent = free_space_percent.filter(|v| (0.0..=100.0).contains(v));
        runtime.cpu_temp_c = cpu_temp_c
            .into_iter()
            .flatten()
            .filter(|v| v.is_finite())
            .reduce(f32::max);
        if device_type.is_none() && !name.trim().is_empty() && !name.contains(char::is_control) {
            *device_type = Some(name);
        }
    } else {
        runtime.state = DiagnosticState::Invalid;
    }
}
