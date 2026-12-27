fn run() -> Result<(), openpilot_ui_application::Error> {
    let mut root = std::env::current_dir()?;
    let mut args = std::env::args().skip(1);
    while let Some(argument) = args.next() {
        match argument.as_str() {
            "--help" | "-h" => {
                println!("Usage: openpilot-ui [--source-root PATH]");
                return Ok(());
            }
            "--source-root" => {
                root = args
                    .next()
                    .ok_or(openpilot_ui_application::Error::Contract(
                        "missing source root",
                    ))?
                    .into()
            }
            _ => {
                return Err(openpilot_ui_application::Error::Contract(
                    "unexpected UI argument",
                ));
            }
        }
    }
    if root.ends_with("openpilot/selfdrive/ui") {
        for _ in 0..3 {
            root.pop();
        }
    }
    let mut runtime = openpilot_ui_application::runtime::Runtime::native(&root)?;
    runtime.run()?;
    Ok(())
}
/// The process that compresses a screen recording is this program again.
fn screen_recorder(arguments: &[String]) -> std::process::ExitCode {
    let code = match openpilot_startup_ui::onroad::recorder_child(arguments) {
        Ok(code) => code,
        Err(error) => {
            eprintln!("{error}");
            1
        }
    };
    std::process::ExitCode::from(u8::try_from(code).unwrap_or(1))
}
fn main() -> std::process::ExitCode {
    let arguments: Vec<_> = std::env::args().skip(1).collect();
    if let Some((_, arguments)) = arguments
        .split_first()
        .filter(|(first, _)| *first == openpilot_startup_ui::onroad::RECORDER_ARGUMENT)
    {
        return screen_recorder(arguments);
    }
    match openpilot_managed_entry::runtime("openpilot.selfdrive.ui.ui", "ui", || {
        run().map_err(openpilot_managed_entry::StepError::raised)
    }) {
        Ok(_) => std::process::ExitCode::SUCCESS,
        Err(error) => {
            openpilot_startup_ui::logging::emit(
                openpilot_logging::record::Level::Error,
                format!("UI stopped: {error}"),
            );
            eprintln!("UI stopped: {error}");
            std::process::ExitCode::FAILURE
        }
    }
}
