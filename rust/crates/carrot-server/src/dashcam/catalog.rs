pub use super::selectors::{segment_file_summary, source_qlog, source_rlog, source_video};
use super::{paths, selectors, Failure};
use crate::{Error, Value};
use num_bigint::BigInt;
use std::{
    collections::HashMap,
    fs,
    path::{Path, PathBuf},
    sync::Mutex,
};

const SEGMENT_SECONDS: i64 = 60;

pub struct Catalog {
    root: PathBuf,
    end_epochs: Mutex<HashMap<Vec<u32>, i64>>,
}
pub type RouteKey = (u8, u32, Vec<u32>, Vec<u32>);
pub fn route_creation_key(route: &Value) -> Result<RouteKey, Failure> {
    let raw = paths::points(route)?;
    let hex = |point: &u32| matches!(*point, 48..=57 | 65..=70 | 97..=102);
    if raw.len() == 20
        && raw[8..10] == [45, 45]
        && raw[..8].iter().all(hex)
        && raw[10..].iter().all(hex)
    {
        let number = raw[..8]
            .iter()
            .filter_map(|point| char::from_u32(*point))
            .collect::<String>();
        let number = u32::from_str_radix(&number, 16)
            .map_err(|_| Error::Source("invalid route count".into()))?;
        Ok((1, number, Vec::new(), raw))
    } else {
        Ok((0, 0, raw.clone(), raw))
    }
}
pub fn segment_creation_key(segment: &Value) -> Result<(RouteKey, BigInt, Vec<u32>), Failure> {
    let raw = paths::points(segment)?;
    let parts = paths::parts(&raw);
    let route = if parts.len() >= 2 {
        Value::Text(parts[..parts.len() - 1].join(&[45, 45][..]))
    } else {
        Value::Text(raw.clone())
    };
    Ok((
        route_creation_key(&route)?,
        paths::segment_index(segment),
        raw,
    ))
}
impl Catalog {
    pub fn new(root: PathBuf) -> Self {
        Self {
            root,
            end_epochs: Mutex::new(HashMap::new()),
        }
    }
    pub fn invalidate(&self) -> Result<(), Failure> {
        self.end_epochs
            .lock()
            .map_err(|_| Error::Source("dashcam epoch lock poisoned".into()))?
            .clear();
        Ok(())
    }
    pub fn segment_is_complete(&self, segment: &Value) -> Result<bool, Failure> {
        selectors::segment_is_complete(&self.root, segment)
    }
    pub fn build_routes(&self) -> Result<Vec<Value>, Failure> {
        if !self.root.is_dir() {
            return Ok(Vec::new());
        }
        let entries =
            fs::read_dir(&self.root).map_err(|error| crate::state::io_error(error, &self.root))?;
        let mut groups: Vec<(Vec<u32>, Vec<Vec<u32>>)> = Vec::new();
        for entry in entries.flatten() {
            if !entry.file_type().is_ok_and(|kind| kind.is_dir()) {
                continue;
            }
            let Value::Text(name) = paths::path_value(Path::new(&entry.file_name())) else {
                continue;
            };
            let parts = paths::parts(&name);
            if parts.len() < 2
                || !parts.last().is_some_and(|part| {
                    !part.is_empty()
                        && part
                            .iter()
                            .all(|point| crate::param_qr::is_python_digit(*point))
                })
            {
                continue;
            }
            let route = parts[..parts.len() - 1].join(&[45, 45][..]);
            if let Some((_, names)) = groups.iter_mut().find(|(value, _)| value == &route) {
                names.push(name);
            } else {
                groups.push((route, vec![name]));
            }
        }
        let mut routes = Vec::new();
        for (route, mut segments) in groups {
            segments.sort_by(|first, second| {
                paths::segment_index(&Value::Text(first.clone()))
                    .cmp(&paths::segment_index(&Value::Text(second.clone())))
                    .then_with(|| first.cmp(second))
            });
            let key = route_creation_key(&Value::Text(route.clone()))?;
            let title = route
                .iter()
                .position(|point| *point != 48)
                .map_or_else(|| route.clone(), |start| route[start..].to_vec());
            let route = Value::Text(route);
            let count = segments.len();
            routes.push((
                key,
                Value::object([
                    ("route", route.clone()),
                    ("title", Value::Text(title)),
                    ("dateLabel", paths::route_date_label(&route)),
                    (
                        "segmentFolders",
                        Value::Array(segments.into_iter().map(Value::Text).collect()),
                    ),
                    ("segmentCount", Value::integer(count)),
                ]),
            ));
        }
        routes.sort_by(|(first, _), (second, _)| second.cmp(first));
        Ok(routes.into_iter().map(|(_, route)| route).collect())
    }
    /// Start (when loggerd noted one) and end of a segment. The note can arrive after the segment
    /// closed, so its absence is never cached.
    fn recording_bounds(&self, segment: &Value) -> Result<(Option<i64>, i64), Failure> {
        let end = self.source_epoch(segment)?;
        if end <= 0 {
            return Ok((None, end));
        }
        let path = self
            .root
            .join(paths::value_path(&Value::Text(paths::points(segment)?))?);
        Ok(corrected(&path).map_or((None, end), |(start, end)| (Some(start), end)))
    }
    fn source_epoch(&self, segment: &Value) -> Result<i64, Failure> {
        let points = paths::points(segment)?;
        if let Some(epoch) = self
            .end_epochs
            .lock()
            .map_err(|_| Error::Source("dashcam epoch lock poisoned".into()))?
            .get(&points)
            .copied()
        {
            return Ok(epoch);
        }
        let (epoch, complete) = selectors::segment_source_time(
            &self
                .root
                .join(paths::value_path(&Value::Text(points.clone()))?),
        );
        if complete {
            self.end_epochs
                .lock()
                .map_err(|_| Error::Source("dashcam epoch lock poisoned".into()))?
                .insert(points, epoch);
        }
        Ok(epoch)
    }
    /// (name, start, end) of every segment with a usable source time. `seed` is the segment before the first one.
    pub(super) fn segment_times(
        &self,
        segments: &[Value],
        seed: &Value,
    ) -> Result<Vec<(Vec<u32>, i64, i64)>, Failure> {
        let mut times = Vec::new();
        let mut previous_index: Option<BigInt> = None;
        let mut previous_end = 0;
        if seed.truth() {
            let (_, end) = self.recording_bounds(seed)?;
            if end > 0 {
                previous_index = Some(paths::segment_index(seed));
                previous_end = end;
            }
        }
        for name in segments {
            let index = paths::segment_index(name);
            let (recorded, end) = self.recording_bounds(name)?;
            if end <= 0 {
                previous_index = None;
                previous_end = 0;
                continue;
            }
            // The next index can still follow a recording gap, and exports can carry equal times.
            let contiguous = previous_end > 0
                && (1..=SEGMENT_SECONDS).contains(&(end - previous_end))
                && previous_index
                    .as_ref()
                    .is_some_and(|previous| index == previous + 1);
            let start = recorded.unwrap_or(if contiguous {
                previous_end
            } else {
                (end - SEGMENT_SECONDS).max(0)
            });
            let start = start.min(end);
            let Value::Text(key) = name else {
                return Err(Error::Source("unhashable segment name".into()).into());
            };
            times.push((key.clone(), start, end));
            previous_index = Some(index);
            previous_end = end;
        }
        Ok(times)
    }
    pub fn compute_segment_times(
        &self,
        segments: &[Value],
        seed: &Value,
    ) -> Result<Value, Failure> {
        let mut times = Vec::new();
        for (key, start, end) in self.segment_times(segments, seed)? {
            crate::json_fields::insert(
                &mut times,
                key,
                Value::object([
                    ("startEpoch", Value::integer(start)),
                    ("endEpoch", Value::integer(end)),
                ]),
            );
        }
        Ok(Value::Object(times))
    }
    /// The first and the last timed source.
    pub fn route_time_bounds(&self, segments: &[Value]) -> Result<(i64, i64), Failure> {
        let (mut first_start, mut first_end) = (None, 0);
        for name in segments {
            (first_start, first_end) = self.recording_bounds(name)?;
            if first_end > 0 {
                break;
            }
        }
        if first_end <= 0 {
            return Ok((0, 0));
        }
        let mut last_end = first_end;
        for name in segments.iter().rev() {
            let (_, end) = self.recording_bounds(name)?;
            if end > 0 {
                last_end = end;
                break;
            }
        }
        let start = first_start.unwrap_or_else(|| (first_end - SEGMENT_SECONDS).max(0));
        Ok((start, last_end))
    }
}

/// `user.carrot.clock`: two 10-digit seconds, start and end, written by loggerd.
fn corrected(segment: &Path) -> Option<(i64, i64)> {
    let mut value = [0_u8; 21];
    let length = rustix::fs::lgetxattr(segment, "user.carrot.clock", &mut value[..]).ok()?;
    let (start, end) = std::str::from_utf8(&value[..length])
        .ok()?
        .split_once(' ')?;
    let epoch = |digits: &str| {
        (digits.len() == 10 && digits.bytes().all(|b| b.is_ascii_digit()))
            .then(|| digits.parse::<i64>().ok())
            .flatten()
    };
    let (start, end) = (epoch(start)?, epoch(end)?);
    (start >= 1_704_067_200 && start < end && end < 2_051_222_400 && end - start <= 86_400)
        .then_some((start, end))
}
