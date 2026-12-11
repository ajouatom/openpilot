//! Parked-screen weather, carrot `Ev6Weather` (EV6 HUD patch v17/v19).
//!
//! Open-Meteo (free, no key). One background thread per process fetches
//! while the parked screen is in use (at most every 10 min), never in the
//! render loop; the last result is cached on disk so it survives restarts
//! and garages without signal. Position: `LastGPSPosition` rounded to about
//! 1 km, else the snapshot's carrotMan position (phone HUD, which has no
//! comma params), else the last known one from the cache.
use serde::{Deserialize, Serialize};
use serde_json::Value;
use std::{
    io::Read,
    path::{Path, PathBuf},
    sync::{Arc, Mutex, OnceLock},
    time::{Duration, Instant, SystemTime, UNIX_EPOCH},
};

const OFF_FLAG: &str = "/data/ev6_weather_off";
const DEFAULT_CACHE: &str = "/data/ev6_weather_cache.json";
const REFRESH: Duration = Duration::from_secs(600);
const RETRY: Duration = Duration::from_secs(120);
const MAX_AGE_S: f64 = 3600.0;
/// Stop fetching this long after the parked screen was last shown.
const IDLE: Duration = Duration::from_secs(900);
const POSITION_PARAMS: [&str; 2] = [
    "/dev/shm/params/d/LastGPSPosition",
    "/data/params/d/LastGPSPosition",
];
const BODY_LIMIT: u64 = 256 * 1024;

/// `EV6_DUST_GRADES`.
pub const DUST_GRADES: [(&str, [u8; 3]); 4] = [
    ("좋음", [38, 166, 91]),
    ("보통", [255, 159, 10]),
    ("나쁨", [255, 59, 48]),
    ("매우나쁨", [175, 82, 222]),
];

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Weather {
    pub kind: String,
    pub label: String,
    pub temp: f64,
    pub max: Option<f64>,
    pub min: Option<f64>,
    pub dust: Option<usize>,
}

/// `ev6_weather_kind`: WMO weather code to (icon, Korean label).
#[must_use]
pub fn kind(code: i64) -> (&'static str, &'static str) {
    match code {
        0 => ("clear", "맑음"),
        1 | 2 => ("partly", "구름조금"),
        45 | 48 => ("cloudy", "안개"),
        71 | 73 | 75 | 77 | 85 | 86 => ("snow", "눈"),
        51..=67 | 80..=82 => ("rain", "비"),
        95.. => ("rain", "뇌우"),
        _ => ("cloudy", "흐림"),
    }
}

/// `ev6_dust_grade`: Korean grades, the worse of PM10 and PM2.5.
#[must_use]
pub fn dust_grade(pm10: Option<f64>, pm25: Option<f64>) -> Option<usize> {
    let pm10 = pm10.map(|v| match v {
        v if v <= 30.0 => 0,
        v if v <= 80.0 => 1,
        v if v <= 150.0 => 2,
        _ => 3,
    });
    let pm25 = pm25.map(|v| match v {
        v if v <= 15.0 => 0,
        v if v <= 35.0 => 1,
        v if v <= 75.0 => 2,
        _ => 3,
    });
    pm10.into_iter().chain(pm25).max()
}

fn number(value: Option<&Value>) -> Option<f64> {
    value.and_then(Value::as_f64).filter(|v| v.is_finite())
}

#[expect(
    clippy::cast_possible_truncation,
    reason = "Python int() of a WMO code"
)]
fn code(value: Option<f64>, default: i64) -> i64 {
    value.map_or(default, |v| v.trunc() as i64)
}

/// `ev6_weather_from_response`.
#[must_use]
pub fn from_response(forecast: &Value, air: Option<&Value>) -> Weather {
    let current = forecast.get("current");
    let daily = forecast.get("daily");
    let first = |key: &str| number(daily.and_then(|d| d.get(key)).and_then(|v| v.get(0)));
    let (icon, label) = kind(code(number(current.and_then(|c| c.get("weather_code"))), 3));
    // `int(first("weather_code") or 0)`
    let (day_icon, day_label) = kind(code(first("weather_code"), 0));
    let chance = first("precipitation_probability_max");
    let rainy = |icon: &str| matches!(icon, "rain" | "snow");
    let label = match chance {
        Some(chance) if rainy(icon) => format!("{label} {chance:.0}%"),
        Some(chance) if rainy(day_icon) && chance >= 30.0 => {
            format!("오늘 {day_label} {chance:.0}%")
        }
        _ => label.to_owned(),
    };
    let air_now = air.and_then(|a| a.get("current"));
    Weather {
        kind: icon.to_owned(),
        label,
        temp: number(current.and_then(|c| c.get("temperature_2m"))).unwrap_or(0.0),
        max: first("temperature_2m_max"),
        min: first("temperature_2m_min"),
        dust: dust_grade(
            number(air_now.and_then(|a| a.get("pm10"))),
            number(air_now.and_then(|a| a.get("pm2_5"))),
        ),
    }
}

#[derive(Default)]
struct Inner {
    data: Option<Weather>,
    /// Unix time of the last successful fetch.
    data_time: f64,
    wanted_until: Option<Instant>,
    last_position: Option<(f64, f64)>,
    fallback_position: Option<(f64, f64)>,
    cache: Option<PathBuf>,
    loaded_cache: bool,
    started: bool,
}

#[derive(Default)]
struct Shared(Mutex<Inner>);

fn shared() -> &'static Arc<Shared> {
    static SHARED: OnceLock<Arc<Shared>> = OnceLock::new();
    SHARED.get_or_init(Arc::default)
}

fn unix_now() -> f64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0.0, |d| d.as_secs_f64())
}

fn round2(value: f64) -> f64 {
    (value * 100.0).round() / 100.0
}

/// Where the cache lives (the phone has no writable `/data`).
pub fn set_cache_path(path: PathBuf) {
    if let Ok(mut inner) = shared().0.lock() {
        inner.cache = Some(path);
    }
}

/// Stores a result as if fetched now (render previews and tests).
pub fn set(data: Weather) {
    if let Ok(mut inner) = shared().0.lock() {
        inner.data = Some(data);
        inner.data_time = unix_now();
        inner.loaded_cache = true;
    }
}

/// `Ev6Weather.snapshot`: the current weather, or `None` while it is off,
/// unknown or older than an hour. Keeps the fetcher wanted.
pub fn snapshot(fallback_position: Option<(f64, f64)>) -> Option<Weather> {
    if Path::new(OFF_FLAG).exists() {
        return None;
    }
    let shared = shared();
    let mut inner = shared.0.lock().ok()?;
    inner.wanted_until = Some(Instant::now() + IDLE);
    inner.fallback_position = fallback_position
        .filter(|(lat, lon)| lat.is_finite() && lon.is_finite() && (*lat != 0.0 || *lon != 0.0))
        .map(|(lat, lon)| (round2(lat), round2(lon)));
    if !inner.loaded_cache {
        inner.loaded_cache = true;
        load_cache(&mut inner);
    }
    if !inner.started && std::env::var_os("EV6_WEATHER_NO_FETCH").is_none() {
        inner.started = true;
        let worker = Arc::clone(shared);
        let spawned = std::thread::Builder::new()
            .name("ev6-weather".into())
            .spawn(move || run(&worker));
        if let Err(error) = spawned {
            eprintln!("EV6 weather: thread failed: {error}");
        }
    }
    if inner.data.is_none() || unix_now() - inner.data_time > MAX_AGE_S {
        return None;
    }
    inner.data.clone()
}

fn cache_path(inner: &Inner) -> PathBuf {
    inner
        .cache
        .clone()
        .unwrap_or_else(|| PathBuf::from(DEFAULT_CACHE))
}

#[derive(Serialize, Deserialize)]
struct Cached {
    time: f64,
    #[serde(default)]
    pos: Option<(f64, f64)>,
    data: Weather,
}

fn load_cache(inner: &mut Inner) {
    let Ok(text) = std::fs::read_to_string(cache_path(inner)) else {
        return;
    };
    let Ok(cached) = serde_json::from_str::<Cached>(&text) else {
        return;
    };
    if cached.pos.is_some() {
        inner.last_position = cached.pos;
    }
    inner.data = Some(cached.data);
    inner.data_time = cached.time;
}

fn param_position() -> Option<(f64, f64)> {
    for path in POSITION_PARAMS {
        let Ok(raw) = std::fs::read(path) else {
            continue;
        };
        let Ok(value) = serde_json::from_slice::<Value>(&raw) else {
            continue;
        };
        if let (Some(lat), Some(lon)) = (
            number(value.get("latitude")),
            number(value.get("longitude")),
        ) {
            return Some((round2(lat), round2(lon)));
        }
    }
    None
}

fn get_json(agent: &ureq::Agent, url: &str) -> Result<Value, String> {
    let mut response = agent.get(url).call().map_err(|e| e.to_string())?;
    let mut body = Vec::new();
    response
        .body_mut()
        .as_reader()
        .take(BODY_LIMIT + 1)
        .read_to_end(&mut body)
        .map_err(|e| e.to_string())?;
    if body.len() as u64 > BODY_LIMIT {
        return Err("response too large".into());
    }
    serde_json::from_slice(&body).map_err(|e| e.to_string())
}

fn fetch(agent: &ureq::Agent, (lat, lon): (f64, f64)) -> Result<Weather, String> {
    let forecast = get_json(
        agent,
        &format!(
            "https://api.open-meteo.com/v1/forecast?latitude={lat}&longitude={lon}\
             &timezone=auto&forecast_days=1&current=temperature_2m,weather_code\
             &daily=weather_code,temperature_2m_max,temperature_2m_min,precipitation_probability_max"
        ),
    )?;
    let air = get_json(
        agent,
        &format!(
            "https://air-quality-api.open-meteo.com/v1/air-quality?latitude={lat}&longitude={lon}\
             &current=pm10,pm2_5"
        ),
    )
    .ok();
    Ok(from_response(&forecast, air.as_ref()))
}

fn run(shared: &Shared) {
    let agent: ureq::Agent = ureq::Agent::config_builder()
        .timeout_global(Some(Duration::from_secs(10)))
        .build()
        .into();
    let mut next_fetch = Instant::now();
    let mut no_position_log: Option<Instant> = None;
    loop {
        std::thread::sleep(Duration::from_secs(5));
        let now = Instant::now();
        let (wanted, fallback) = match shared.0.lock() {
            Ok(inner) => (
                inner.wanted_until.is_some_and(|until| now <= until),
                inner.fallback_position,
            ),
            Err(_) => return,
        };
        if !wanted || now < next_fetch || Path::new(OFF_FLAG).exists() {
            continue;
        }
        let position = param_position().or(fallback);
        let position = match shared.0.lock() {
            Ok(mut inner) => {
                if position.is_some() {
                    inner.last_position = position;
                }
                inner.last_position
            }
            Err(_) => return,
        };
        let Some(position) = position else {
            if no_position_log.is_none_or(|at| now >= at) {
                no_position_log = Some(now + Duration::from_secs(600));
                eprintln!("EV6 weather: no GPS position yet");
            }
            next_fetch = now + Duration::from_secs(30);
            continue;
        };
        match fetch(&agent, position) {
            Ok(data) => {
                let time = unix_now();
                let cache = match shared.0.lock() {
                    Ok(mut inner) => {
                        inner.data = Some(data.clone());
                        inner.data_time = time;
                        cache_path(&inner)
                    }
                    Err(_) => return,
                };
                let cached = Cached {
                    time,
                    pos: Some(position),
                    data,
                };
                if let Ok(text) = serde_json::to_string(&cached) {
                    let _ = std::fs::write(cache, text);
                }
                next_fetch = now + REFRESH;
            }
            Err(error) => {
                eprintln!("EV6 weather: fetch failed: {error}");
                next_fetch = now + RETRY;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn response_follows_carrot() {
        let forecast = json!({
            "current": {"temperature_2m": 18.4, "weather_code": 0},
            "daily": {"weather_code": [61], "temperature_2m_max": [21.2],
                      "temperature_2m_min": [12.0], "precipitation_probability_max": [40]}
        });
        let air = json!({"current": {"pm10": 35.0, "pm2_5": 10.0}});
        let weather = from_response(&forecast, Some(&air));
        assert_eq!(weather.kind, "clear");
        assert_eq!(weather.label, "오늘 비 40%");
        assert_eq!(weather.max, Some(21.2));
        assert_eq!(weather.dust, Some(1));
        let raining = json!({"current": {"temperature_2m": 9.0, "weather_code": 63},
                             "daily": {"precipitation_probability_max": [80]}});
        assert_eq!(from_response(&raining, None).label, "비 80%");
        assert_eq!(from_response(&json!({}), None).label, "흐림");
        assert_eq!(kind(96), ("rain", "뇌우"));
        assert_eq!(dust_grade(None, None), None);
    }
}
