//! Vehicle half of the pinned Jetson boot gate. The host verifies the signed release.
use super::{Client, Transport};
use crate::{Deadline, Error};
use serde_json::Value;
use std::time::{Duration, Instant};

impl<T: Transport> Client<T> {
    pub(super) fn boot_update(&mut self, hello: &Value) -> Result<(), Error> {
        if hello["carrot_host"] != "jetson" || hello["carrot_boot_update_v1"] != true {
            return Ok(());
        }
        // carrot's wait_for_boot_update: the boot's catalog model's release.
        let app = self
            .app
            .as_ref()
            .ok_or(Error::Contract("App setup missing"))?;
        let release = crate::jetson_model::boot_release(&app.catalog, &hello["usb_source_commit"])?;
        crate::diag::log(
            Some(&app.cache),
            format!(
                "boot gate: Jetson runs {}, asking for {}",
                hello["usb_source_commit"], release["source_commit"]
            ),
        );
        let release = serde_json::to_vec(&release)?;
        let mut shown = Value::Null;
        while self.app.as_ref().is_some_and(|app| (app.connected)()) {
            let deadline = Deadline::after(Duration::from_secs(2))?;
            self.send(0x4003, &release, deadline)?;
            self.provision_wifi(false)?;
            let sequence = self.send(12, b"{}", deadline)?;
            let state: Value =
                serde_json::from_slice(&self.expect_setup(13, sequence, deadline)?.payload)?;
            if !state["carrot_update"].is_object() {
                // The gate handed USB to the runtime before our last request.
                // Greet the runtime instead of sending the release forever.
                break;
            }
            let update = state
                .get("carrot_update")
                .filter(|value| serde_json::to_vec(value).is_ok_and(|bytes| bytes.len() <= 16384))
                .cloned()
                .unwrap_or_else(|| serde_json::json!({}));
            if update["state"] != shown {
                shown = update["state"].clone();
                crate::diag::log(
                    self.app.as_ref().map(|app| app.cache.as_path()),
                    format!("boot gate: {shown} {}", update["error"]),
                );
            }
            self.report("updating", "boot-update", Some(hello), None);
            if let Ok(mut status) = self.status.lock() {
                status["host_update"] = update.clone();
            }
            if update["state"] == "ready" {
                break;
            }
            let started = Instant::now();
            while started.elapsed() < Duration::from_millis(500) {
                if self.app.as_ref().is_none_or(|app| !(app.connected)()) {
                    return Err(Error::Closed);
                }
                std::thread::sleep(Duration::from_millis(25));
            }
        }
        // A gate cannot serve inference. Require a fresh runtime HELLO even after ready.
        Err(Error::Peer(super::RUNTIME_HANDOFF.into()))
    }
}
