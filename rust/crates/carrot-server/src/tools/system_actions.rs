use super::{
    context::{Context, Reply},
    policy::Action,
    runner::{Command, Failure},
};
use crate::{Error, Value};
use std::fs;

pub(super) async fn run(context: &Context, action: Action) -> Result<Reply, Failure> {
    match action {
        Action::CaptureTmux => {
            context.progress("capture tmux", 1, 1)?;
            let path = &context.config.paths.tmux_log;
            let target = path.clone();
            let removed = tokio::task::spawn_blocking(move || fs::remove_file(target))
                .await
                .map_err(|error| Error::Source(error.to_string()))?;
            match removed {
                Ok(()) => {}
                Err(error) if error.kind() == std::io::ErrorKind::NotFound => {}
                Err(error) => {
                    return Ok(capture_failure(
                        crate::state::io_error(error, path).to_string(),
                    ))
                }
            }
            let argv = [
                "tmux".into(),
                "capture-pane".into(),
                "-pq".into(),
                "-S-1000".into(),
            ];
            let result = context
                .runner
                .sync(Command {
                    argv: &argv,
                    cwd: None,
                    timeout: None,
                })
                .await?;
            let (stdout, stderr) = result.streams.unwrap_or_default();
            if result.code != 0 {
                return Ok(capture_failure(if stderr.is_empty() {
                    stdout.trim().into()
                } else {
                    stderr.trim().into()
                }));
            }
            let target = path.clone();
            let repository = context.config.paths.repository.clone();
            tokio::task::spawn_blocking(move || -> Result<(), Error> {
                if let Some(parent) = target.parent() {
                    fs::create_dir_all(parent)
                        .map_err(|error| crate::state::io_error(error, parent))?;
                }
                fs::write(&target, &stdout)
                    .map_err(|error| crate::state::io_error(error, &target))?;
                openpilot_web_upload::egpu_diagnostics::append_report(&target, &repository);
                Ok(())
            })
            .await
            .map_err(|error| Error::Source(error.to_string()))??;
            Ok(Reply::ok(Value::object([
                ("ok", Value::Bool(true)),
                ("out", Value::text("tmux log captured")),
                ("file", Value::text("/download/tmux.log")),
            ])))
        }
        Action::Calibration => {
            let result = super::files::calibration(context)?;
            if context.streaming() {
                if let Some(id) = &context.id {
                    context.jobs.finish(id, true, result.value.clone())?;
                }
                let mut stopped = context.runner.stopped.clone();
                tokio::select! {_=tokio::time::sleep(std::time::Duration::from_secs(1))=>{},_=stopped.changed()=>return Err(Failure::Cancelled)}
                crate::system::actions::spawn_reboot(0.0)?;
            } else {
                crate::system::actions::spawn_reboot(1.0)?;
            }
            Ok(result)
        }
        Action::Reboot => {
            context.progress("request reboot", 1, 1)?;
            crate::system::actions::spawn_reboot(0.0)?;
            Ok(Reply::ok(Value::object([
                ("ok", Value::Bool(true)),
                ("out", Value::text("reboot requested")),
            ])))
        }
        // Unlike /api/poweroff this does not ask for a disengaged car: the
        // driver confirmed it in the page.
        Action::Poweroff => {
            context.progress("power off", 1, 1)?;
            openpilot_hardware_control::reboot::Config::for_runtime()
                .and_then(|config| config.device_only())
                .map_err(|error| Error::Source(error.to_string()))?;
            let argv = ["sudo".into(), "-n".into(), "poweroff".into()];
            let result = context
                .runner
                .sync(Command {
                    argv: &argv,
                    cwd: None,
                    timeout: Some(std::time::Duration::from_secs(15)),
                })
                .await?;
            if result.code != 0 {
                return context.result(result, None);
            }
            Ok(Reply::ok(Value::object([
                ("ok", Value::Bool(true)),
                ("out", Value::text("power off requested")),
            ])))
        }
        Action::Rebuild => {
            let result = context.stage_update("HEAD", None, false, false).await?;
            if result.code != 0 {
                return context.result(result, None);
            }
            // Package repair completed in staging; normal reboot activates it.
            crate::system::actions::spawn_reboot(0.0)?;
            Ok(Reply::ok(Value::object([
                ("ok", Value::Bool(true)),
                ("staged", Value::Bool(true)),
                ("rebooting", Value::Bool(true)),
                (
                    "out",
                    Value::text("Verified native package repair staged; reboot requested"),
                ),
            ])))
        }
        _ => Err(Error::Source("unexpected Tools system action".into()).into()),
    }
}
fn capture_failure(output: String) -> Reply {
    Reply::ok(Value::object([
        ("ok", Value::Bool(false)),
        ("error", Value::text("tmux capture failed")),
        ("error_code", Value::text("TMUX_CAPTURE_FAIL")),
        ("out", Value::text(&output)),
    ]))
}
