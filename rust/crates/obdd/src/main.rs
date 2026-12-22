//! obdd: BLE ELM327 OBD dongle -> cereal obdData (~1 Hz, logged). The manager runs it onroad while ObdBleDongle
//! is on (obd/obdd.py main).
use openpilot_cereal::{
    car_capnp::{car_params, car_state},
    log_capnp::event,
};
use openpilot_managed_entry::StepError;
use openpilot_messaging::{
    runtime::{PubMaster, SubMaster},
    state::Options,
};
use openpilot_obdd::{
    diag_decode::DIAG_DIR,
    link::BleLink,
    obdd::{Host, Obdd, Profile, Snapshot},
    rest, wire,
};
use openpilot_params::Params;
use std::{
    path::Path,
    process::ExitCode,
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc,
    },
    time::Duration,
};

#[derive(Debug, thiserror::Error)]
enum Error {
    #[error(transparent)]
    Io(#[from] std::io::Error),
    #[error(transparent)]
    Params(#[from] openpilot_params::Error),
    #[error(transparent)]
    Messaging(#[from] openpilot_messaging::runtime::Error),
}

fn monotonic() -> f64 {
    let now = rustix::time::clock_gettime(rustix::time::ClockId::Monotonic);
    now.tv_sec as f64 + now.tv_nsec as f64 / 1e9
}

struct Device {
    params: Arc<Params>,
    publisher: PubMaster,
    /// carState for the web DTC clear's park check.
    car: SubMaster,
    stop: Arc<AtomicBool>,
}

impl Host for Device {
    fn enabled(&mut self) -> bool {
        self.params.get_bool("ObdBleDongle").unwrap_or(false)
            && !rest::resting(
                &self.params,
                Path::new("/dev/shm/carrot-bluetooth"),
                monotonic(),
            )
    }

    fn clock(&mut self) -> f64 {
        monotonic()
    }

    /// Ends early once the process is told to stop.
    fn sleep(&mut self, seconds: f64) {
        let end = monotonic() + seconds;
        while !self.stop.load(Ordering::Relaxed) {
            let left = end - monotonic();
            if left <= 0.0 {
                break;
            }
            std::thread::sleep(Duration::from_secs_f64(left.min(0.05)));
        }
    }

    /// CarParams is written by card at the start of the drive.
    fn profile(&mut self) -> Option<Profile> {
        let raw = self.params.get("CarParams").ok()??;
        let options = capnp::message::ReaderOptions::new();
        let message = capnp::serialize::read_message(&mut raw.as_slice(), options).ok()?;
        let car = message.get_root::<car_params::Reader<'_>>().ok()?;
        Some(wire::profile_of(
            car.get_brand().ok()?.to_str().ok()?,
            car.get_flags(),
        ))
    }

    fn send(&mut self, snapshot: &Snapshot) {
        let event =
            wire::event(snapshot, (monotonic() * 1e9) as u64).map_err(|error| error.to_string());
        let sent = event.and_then(|bytes| {
            self.publisher
                .send("obdData", &bytes)
                .map_err(|error| error.to_string())
        });
        if let Err(error) = sent {
            eprintln!("obdd: publish failed: {error}");
        }
    }

    /// diag.is_parked on a live, valid carState: P and standstill.
    fn parked(&mut self) -> bool {
        if self.car.update(Duration::ZERO).is_err() {
            return false;
        }
        let Ok(topic) = self.car.state.topic("carState") else {
            return false;
        };
        let car = match topic.event().ok().and_then(|event| event.which().ok()) {
            Some(event::CarState(Ok(car))) => car,
            _ => return false,
        };
        topic.alive
            && topic.valid
            && car.get_standstill()
            && car.get_gear_shifter() == Ok(car_state::GearShifter::Park)
    }
}

/// Returns only when SIGINT/SIGTERM arrives, after the dongle is released and the radio is back as it was.
fn run(stop: &Arc<AtomicBool>) -> Result<(), Error> {
    for signal in [signal_hook::consts::SIGINT, signal_hook::consts::SIGTERM] {
        signal_hook::flag::register(signal, Arc::clone(stop))?;
    }
    let params = Arc::new(Params::for_runtime()?);
    let picked = Arc::clone(&params);
    // ObdBleAddress: picked on the Carrot Web Bluetooth page
    let target = move || {
        let address = picked
            .get("ObdBleAddress")
            .ok()
            .flatten()
            .unwrap_or_default();
        String::from_utf8_lossy(&address).into_owned()
    };
    let host = Device {
        params,
        publisher: PubMaster::for_runtime(&["obdData"])?,
        car: SubMaster::for_runtime(&["carState"], Options::default())?,
        stop: Arc::clone(stop),
    };
    // the Carrot Web OBD tool's file queue
    std::fs::create_dir_all(DIAG_DIR)?;
    let mut daemon = Obdd::new(BleLink::new(Box::new(target), Arc::clone(stop))?, host);
    daemon.core.qdir = Some(DIAG_DIR.into());
    while !stop.load(Ordering::Relaxed) {
        daemon.step();
    }
    daemon.shutdown();
    Ok(())
}

fn main() -> ExitCode {
    let stop = Arc::new(AtomicBool::new(false));
    let body = || match run(&stop) {
        Ok(()) => Err(StepError::Interrupted), // the manager's SIGINT is the only way out
        Err(error) => Err(StepError::raised(error)),
    };
    match openpilot_managed_entry::runtime("openpilot.selfdrive.carrot.obd.obdd", "obdd", body) {
        Ok(_) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("obdd: {error}");
            ExitCode::FAILURE
        }
    }
}
