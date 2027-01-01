//! Ordered manager catalog policy ported from system/manager/process_config.py.
//! Source launch metadata is provenance, not executable fallback configuration.
pub mod binding;
mod catalog;
pub use catalog::{catalog, Descriptor, ImportConfig, RustAvailability, SourceProcess};

#[derive(Debug, thiserror::Error)]
pub enum Error {
    #[error("fatal Cython get_int conversion for {key}: {source}")]
    Integer {
        key: String,
        source: openpilot_beepd::IntegerError,
    },
    #[error("parameter exception: {0}")]
    Parameter(#[from] openpilot_params::Error),
}

/// Integer conversion errors are fatal at the original Cython boundary, even
/// within a Python `except Exception` block. Callers must not default them.
pub trait Parameters {
    fn get_bool(&mut self, key: &str) -> Result<bool, Error>;
    fn get_int(&mut self, key: &str) -> Result<i32, Error>;
    fn get_bool_default(&mut self, key: &str) -> Result<bool, Error>;
    fn put_bool(&mut self, key: &str, value: bool) -> Result<(), Error>;
    /// Whether a text setting holds anything.
    fn is_set(&mut self, key: &str) -> bool;
}

fn raw(params: &openpilot_params::Params, key: &str) -> Result<Vec<u8>, Error> {
    match params.get(key) {
        Ok(value) => Ok(value.unwrap_or_default()),
        // The source C++ read_file returns empty on filesystem read errors.
        Err(openpilot_params::Error::Io(_)) => Ok(Vec::new()),
        Err(error) => Err(error.into()),
    }
}

impl Parameters for openpilot_params::Params {
    fn get_bool(&mut self, key: &str) -> Result<bool, Error> {
        Ok(raw(self, key)? == b"1")
    }
    fn get_int(&mut self, key: &str) -> Result<i32, Error> {
        integer_value(key, &raw(self, key)?)
    }
    fn get_bool_default(&mut self, key: &str) -> Result<bool, Error> {
        let value = raw(self, key)?;
        if value.is_empty() {
            Ok(openpilot_params::metadata(key).and_then(|info| info.default) == Some("1"))
        } else {
            Ok(value == b"1")
        }
    }
    fn put_bool(&mut self, key: &str, value: bool) -> Result<(), Error> {
        match openpilot_params::Params::put_bool(self, key, value) {
            // Cython ignores the C++ putBool return code.
            Ok(()) | Err(openpilot_params::Error::Io(_)) => Ok(()),
            Err(error) => Err(error.into()),
        }
    }
    fn is_set(&mut self, key: &str) -> bool {
        raw(self, key).is_ok_and(|value| !value.is_empty())
    }
}

/// The listen button of Carrot Web > Tools (`EngineSoundPreview`). Like `car_speaker`, a value that cannot be read
/// counts as off: a sound must never stop the manager.
fn listening(params: &mut impl Parameters) -> bool {
    params
        .get_int("EngineSoundPreview")
        .is_ok_and(|sound| sound > 0)
}

/// Who plays the engine sound: 0 soundd, 1 `car_audio`, 2 carrot-server for a phone. The car counts only once one is
/// picked: a restored settings backup brings the output without the car, and the sound then stays with the comma.
fn output(params: &mut impl Parameters) -> i32 {
    match params.get_int("VirtualShiftOutput") {
        Ok(1) if params.is_set("CarAudioAddress") => 1,
        Ok(2) => 2,
        _ => 0,
    }
}

/// The engine sound goes to a car over Bluetooth: `car_audio` runs, and obdd rests (obdd `rest.rs`).
pub fn car_speaker(params: &mut impl Parameters) -> bool {
    output(params) == 1
        && (params.get_bool("VirtualShiftTest").unwrap_or(false) || listening(params))
}

/// Preserve the source's Cython integer conversion for startup migrations too.
pub fn integer_value(key: &str, value: &[u8]) -> Result<i32, Error> {
    openpilot_beepd::integer(value).map_err(|source| Error::Integer {
        key: key.to_owned(),
        source,
    })
}

pub trait GpsPaths {
    fn exists(&mut self, path: &str) -> bool;
}
pub struct SystemGpsPaths;
impl GpsPaths for SystemGpsPaths {
    fn exists(&mut self, path: &str) -> bool {
        std::path::Path::new(path).exists()
    }
}

#[derive(Debug, Clone, Copy)]
pub struct State {
    pub started: bool,
    pub not_car: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Predicate {
    DriverView,
    NotCar,
    IsCar,
    Logging,
    Ublox,
    Joystick,
    NotJoystick,
    LongManeuver,
    LatManeuver,
    NotLongManeuver,
    QcomGps,
    Always,
    Onroad,
    Offroad,
    Updated,
    DriverMonitoring,
    DriverMonitoringModel,
    SignalObserver,
    ShareData,
    WebRtc,
    C3xLite,
    ClusterHud,
    ObdBle,
    CarSpeaker,
    CommaPreview,
    All(&'static [Predicate]),
    Any(&'static [Predicate]),
}

fn caught(result: Result<bool, Error>) -> Result<bool, Error> {
    match result {
        Err(Error::Parameter(_)) => Ok(false),
        other => other,
    }
}
fn ublox_available(paths: &mut impl GpsPaths) -> bool {
    paths.exists("/dev/ttyHS0") && !paths.exists("/persist/comma/use-quectel-gps")
}

impl Predicate {
    /// Evaluates the callback only. The manager owns enabled/not_run filtering.
    pub fn evaluate(
        self,
        state: State,
        params: &mut impl Parameters,
        paths: &mut impl GpsPaths,
    ) -> Result<bool, Error> {
        use Predicate::*;
        let State { started, not_car } = state;
        Ok(match self {
            DriverView => started || params.get_bool("IsDriverViewEnabled")?,
            NotCar => started && not_car,
            IsCar => started && !not_car,
            Logging => {
                let run = !not_car || !params.get_bool("DisableLogging")?;
                started && run
            }
            Ublox => {
                let available = ublox_available(paths);
                if available != params.get_bool("UbloxAvailable")? {
                    params.put_bool("UbloxAvailable", available)?;
                }
                started && available
            }
            Joystick => started && params.get_bool("JoystickDebugMode")?,
            NotJoystick => started && !params.get_bool("JoystickDebugMode")?,
            LongManeuver => started && params.get_bool("LongitudinalManeuverMode")?,
            LatManeuver => started && params.get_bool("LateralManeuverMode")?,
            NotLongManeuver => started && !params.get_bool("LongitudinalManeuverMode")?,
            QcomGps => started && !ublox_available(paths),
            Always => true,
            Onroad => started,
            Offroad => !started,
            // updated ends at once while updates are off, and would be started
            // again every half second.
            Updated => params.get_bool("SoftwareMenu")? && !params.get_bool("DisableUpdates")?,
            DriverMonitoring => started || params.get_bool("IsDriverViewEnabled")?,
            // joongyu01/carrot-wip-dev 2c1a2dace: the three-CANCEL session
            // marker only pauses inference inside dmonitoringmodeld
            // (`session_pause`); the process stays up for the whole drive.
            DriverMonitoringModel => {
                (started && params.get_bool("DriverMonitoringEnabled")?)
                    || params.get_bool("IsDriverViewEnabled")?
            }
            // signal_color_shadow.requested(): the production flag is
            // signal_mode() > 0, i.e. SignalAssistMode 1 or 2. An unreadable
            // setting never starts the observer.
            SignalObserver => {
                started
                    && params
                        .get_int("SignalAssistMode")
                        .is_ok_and(|mode| mode == 1 || mode == 2)
            }
            ShareData => started && params.get_bool("ShareData")?,
            // The native web sends its own video. Its start script keeps this link.
            WebRtc => {
                params.get_bool("CarrotVisionEnabled")?
                    && !paths.exists("/dev/shm/carrot_web_native")
            }
            C3xLite => started && params.get_bool("HardwareC3xLite")?,
            ClusterHud => caught(params.get_int("ClusterHud").map(|value| value == 1))?,
            // Onroad only: offroad (or param off) stops obdd, which releases the BLE
            // dongle for the phone app.
            ObdBle => started && params.get_bool("ObdBleDongle")?,
            CarSpeaker => car_speaker(params),
            // soundd runs onroad anyway; this starts it for the listen button of a parked car.
            CommaPreview => listening(params) && output(params) == 0,
            All(predicates) => {
                for predicate in predicates {
                    if !predicate.evaluate(state, params, paths)? {
                        return Ok(false);
                    }
                }
                true
            }
            Any(predicates) => {
                for predicate in predicates {
                    if predicate.evaluate(state, params, paths)? {
                        return Ok(true);
                    }
                }
                false
            }
        })
    }
}
