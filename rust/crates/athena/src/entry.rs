use crate::{
    logging, runtime,
    state::{Config, Shared, Stop},
    supervisor, Error,
};
use openpilot_crash_reporting::{sdk::NativeSdk, Project, Reporter, RuntimeInputs};
use openpilot_managed_entry::StepError;
use std::{process::ExitCode, sync::Arc};

pub fn main(supervise: bool) -> ExitCode {
    match run(supervise) {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("athena: {error}");
            ExitCode::FAILURE
        }
    }
}
fn run(supervise: bool) -> Result<(), Error> {
    let args: Vec<_> = std::env::args().skip(1).collect();
    if args == ["--help"] {
        println!("Automatic Athena transfers are disabled. This command is available for host validation with a loopback ATHENA_HOST.");
        return Ok(());
    }
    if !args.is_empty() {
        return Err(Error::Contract("unexpected argument"));
    }
    let config = Config::for_runtime()?;
    let local_fixture = config.pc
        && url::Url::parse(&config.host).is_ok_and(|url| {
            matches!(url.host(), Some(url::Host::Ipv4(ip)) if ip.is_loopback())
                || matches!(url.host(), Some(url::Host::Ipv6(ip)) if ip.is_loopback())
        });
    if !local_fixture {
        return Err(Error::Contract("automatic Athena transfers are disabled"));
    }
    let stop = Stop::default();
    signal_hook::flag::register(signal_hook::consts::SIGINT, stop.signal_flag())?;
    signal_hook::flag::register(signal_hook::consts::SIGTERM, stop.signal_flag())?;
    let shared = Arc::new(Shared::new(config)?);
    if supervise {
        return supervisor::run(&shared, &stop);
    }
    logging::inherit(&shared)?;
    shared.factory.bind_global(
        [(
            "daemon".into(),
            openpilot_logging::Value::Text("athenad".into()),
        )]
        .into_iter()
        .collect(),
    )?;
    let mut reporter = Reporter {
        sdk: NativeSdk::default(),
        inputs: RuntimeInputs::new(shared.config.basedir.clone()),
        logger: shared.factory.logger(),
    };
    reporter.init(Project::Selfdrive)?;
    openpilot_managed_entry::launch(
        &mut reporter,
        "openpilot.system.athena.athenad",
        "athenad",
        || Ok(()),
        |()| Ok(shared),
        |shared, _| runtime::run(shared, &stop).map_err(StepError::raised),
    )?;
    Ok(())
}
