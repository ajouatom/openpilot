//! `car_audio`: runs while a car is the output of the virtual gears' sound (manager-catalog `car_speaker`), parked or not.
use openpilot_car_audio::daemon::{Daemon, World};
use openpilot_logging::producer::Factory;
use openpilot_managed_entry::StepError;
use openpilot_messaging::{runtime::SubMaster, state::Options};
use openpilot_params::Params;
use openpilot_soundd::engine::{self, Car};
use std::{process::ExitCode, time::Duration};

#[derive(Debug, thiserror::Error)]
enum Error {
    #[error(transparent)]
    Io(#[from] std::io::Error),
    #[error(transparent)]
    Params(#[from] openpilot_params::Error),
    #[error(transparent)]
    Messaging(#[from] openpilot_messaging::runtime::Error),
}

fn run() -> Result<(), Error> {
    let mut messages = SubMaster::for_runtime(&["carState"], Options::default())?;
    let car = move |now| {
        // A failed read leaves the last state to grow stale: the voice then ends by itself.
        let _ = messages.update(Duration::ZERO);
        messages
            .state
            .topic("carState")
            .map_or_else(|_| Car::default(), |topic| engine::car(topic, now))
    };
    let folder = "/dev/shm/carrot-bluetooth".into();
    let mut world = World::new(Params::for_runtime()?, Box::new(car), folder);
    world.log = Factory::for_runtime()
        .map(|factory| factory.logger())
        .map_err(|error| eprintln!("car_audio log: {error}"))
        .ok();
    let runtime = tokio::runtime::Builder::new_current_thread()
        .enable_all()
        .build()?;
    runtime.block_on(Daemon::new(world).run());
    Ok(())
}

fn main() -> ExitCode {
    match openpilot_managed_entry::runtime(
        "openpilot.selfdrive.carrot.car_audio",
        "car_audio",
        || run().map_err(StepError::raised),
    ) {
        Ok(_) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("car_audio: {error}");
            ExitCode::FAILURE
        }
    }
}
