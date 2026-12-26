use super::{
    Params, ReadError, WriteError,
    storage::{lock, version},
    valid_setting_text,
};
use crate::transfer::Staged;
use rustix::fs::{AtFlags, unlinkat};
use serde::Serialize;
use serde_json::Value;
use std::io::{self, Write};

const PERSISTENT: &str = "NavDestination";
const WAYPOINTS: &str = "NavDestinationWaypoints";
const TEMPORARY: &str = "NavDestinationTemporary";
/// paramsd writes each GPS fix here, in shared memory, and removes it when it starts.
const POSITION: &str = "LastGPSPosition";
const POSITION_AGE: std::time::Duration = std::time::Duration::from_secs(60);
const MAX_BYTES: u64 = 64 * 1024;

#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Destination {
    pub latitude: f64,
    pub longitude: f64,
    pub place_name: String,
}

impl Destination {
    pub const PLACE_NAME_LIMIT: usize = 256;

    fn valid_coordinates(&self) -> bool {
        self.latitude.abs() <= 85.05112878 && self.longitude.abs() <= 180.0
    }

    pub fn valid(&self) -> bool {
        self.valid_coordinates()
            && self.place_name.chars().count() <= Self::PLACE_NAME_LIMIT
            && valid_setting_text(&self.place_name)
            // navd treats this exact label as a command to remove both destinations.
            && self.place_name != "External Navi"
    }

    /// Great-circle distance in meters. This is not a driving distance.
    pub fn distance_m(&self, from: &Self) -> f64 {
        const EARTH_RADIUS_M: f64 = 6_371_008.8;
        let (a, b) = (self.latitude.to_radians(), from.latitude.to_radians());
        let latitude = ((a - b) / 2.0).sin();
        let longitude = ((self.longitude - from.longitude).to_radians() / 2.0).sin();
        let h = latitude * latitude + a.cos() * b.cos() * longitude * longitude;
        2.0 * EARTH_RADIUS_M * h.sqrt().min(1.0).asin()
    }

    fn decode(bytes: &[u8]) -> Option<Self> {
        let value: Value = serde_json::from_slice(bytes).ok()?;
        // Existing callers may store coordinates as decimal strings.
        let coordinate = |v: &Value| v.as_f64().or_else(|| v.as_str()?.trim().parse().ok());
        let latitude = coordinate(value.get("latitude")?)?;
        let longitude = coordinate(value.get("longitude")?)?;
        // navd can use the coordinates even when a legacy caller omitted the label.
        let place_name = value
            .get("place_name")
            .and_then(Value::as_str)
            .filter(|name| valid_setting_text(name))
            .map(|name| name.chars().take(Self::PLACE_NAME_LIMIT).collect())
            .unwrap_or_else(|| format!("{latitude:.5}, {longitude:.5}"));
        let destination = Self {
            latitude,
            longitude,
            place_name,
        };
        destination.valid_coordinates().then_some(destination)
    }
}

#[derive(Debug, PartialEq)]
pub struct DestinationSnapshot {
    pub destination: Option<Destination>,
    pub revision: String,
    pub has_waypoints: bool,
    pub invalid_destination: bool,
}

struct Stored {
    persistent: Option<Vec<u8>>,
    waypoints: Option<Vec<u8>>,
    temporary: Option<Vec<u8>>,
    revision: String,
}

impl Stored {
    fn read(params: &Params, memory: &Params) -> Result<Self, ReadError> {
        let read = |source: &Params, key| match source.value_with_metadata(key, MAX_BYTES) {
            Ok((bytes, meta)) => {
                let tag = version(&meta, &bytes);
                Ok((Some(bytes), tag))
            }
            Err(ReadError::MissingKey) => Ok((None, "missing".to_owned())),
            Err(error) => Err(error),
        };
        let (persistent, p) = read(params, PERSISTENT)?;
        let (waypoints, w) = read(params, WAYPOINTS)?;
        let (temporary, t) = read(memory, TEMPORARY)?;
        Ok(Self {
            persistent,
            waypoints,
            temporary,
            revision: format!("{p}.{w}.{t}"),
        })
    }

    fn snapshot(self) -> DestinationSnapshot {
        // Match navd's precedence before parsing. A corrupt temporary value
        // hides any older route, but the user can still clear it by revision.
        let active = self
            .temporary
            .as_deref()
            .filter(|v| !v.is_empty())
            .or(self.persistent.as_deref().filter(|v| !v.is_empty()));
        let destination = active.and_then(Destination::decode);
        DestinationSnapshot {
            invalid_destination: active.is_some() && destination.is_none(),
            destination,
            revision: self.revision,
            has_waypoints: self.waypoints.is_some_and(|v| !v.is_empty()),
        }
    }
}

fn stage<'a>(
    params: &'a Params,
    key: &'static str,
    value: Option<&[u8]>,
) -> io::Result<Option<Staged<'a>>> {
    let Some(bytes) = value else { return Ok(None) };
    let mut staged = Staged::for_batch(&params.1, key)?;
    staged.file.write_all(bytes)?;
    staged.file.sync_all()?;
    Ok(Some(staged))
}

fn publish(params: &Params, key: &str, file: Option<Staged<'_>>) -> io::Result<()> {
    if let Some(file) = file {
        file.move_to(&params.0)
    } else {
        unlinkat(&params.0.0, key, AtFlags::empty())?;
        Ok(())
    }
}

impl Params {
    /// Read from the shared-memory store. A parked device keeps its last fix;
    /// while driving, an old one no longer says where the car is.
    pub fn last_position(&self, onroad: bool) -> Option<Destination> {
        let (bytes, meta) = self.value_with_metadata(POSITION, 4096).ok()?;
        let recent = || {
            meta.modified()
                .is_ok_and(|at| at.elapsed().is_ok_and(|age| age < POSITION_AGE))
        };
        (!onroad || recent())
            .then(|| Destination::decode(&bytes))
            .flatten()
    }

    pub fn destination(&self, memory: &Params) -> Result<DestinationSnapshot, ReadError> {
        Ok(Stored::read(self, memory)?.snapshot())
    }

    /// Native writers lock one root at a time. Always take persistent first.
    /// There is no atomic rename across the two filesystems. Stage both new
    /// and rollback values before publishing, then switch the RAM key last.
    pub fn write_destination(
        &self,
        memory: &Params,
        expected: &str,
        destination: Option<Destination>,
    ) -> Result<DestinationSnapshot, WriteError> {
        if destination.as_ref().is_some_and(|d| !d.valid()) {
            return Err(WriteError::Forbidden);
        }
        let encoded = destination
            .as_ref()
            .map(serde_json::to_vec)
            .transpose()
            .map_err(|_| WriteError::Forbidden)?;
        let _persistent = lock(&self.1)?;
        let _temporary = lock(&memory.1)?;
        let current = Stored::read(self, memory)?;
        if current.revision != expected {
            return Err(WriteError::Conflict);
        }

        let empty = Some(b"".as_slice());
        let mut changes = Vec::new();
        for (params, key, before, after) in [
            (self, PERSISTENT, current.persistent.as_deref(), empty),
            (self, WAYPOINTS, current.waypoints.as_deref(), empty),
            (
                memory,
                TEMPORARY,
                current.temporary.as_deref(),
                encoded.as_deref(),
            ),
        ] {
            if before != after {
                let next = stage(params, key, after).map_err(ReadError::from)?;
                let restore = stage(params, key, before).map_err(ReadError::from)?;
                changes.push((params, key, next, restore));
            }
        }
        let mut applied = 0;
        let result = (|| -> Result<_, ReadError> {
            for (params, key, next, _) in &mut changes {
                publish(params, key, next.take())?;
                applied += 1;
            }
            self.0.0.sync_all()?;
            memory.0.0.sync_all()?;
            let saved = Stored::read(self, memory)?;
            if saved.persistent.as_deref() != empty
                || saved.waypoints.as_deref() != empty
                || saved.temporary != encoded
            {
                return Err(ReadError::Io);
            }
            Ok(saved.snapshot())
        })();
        if result.is_err() {
            // Best effort even if a later rollback operation also fails.
            for (params, key, _, restore) in changes[..applied].iter_mut().rev() {
                let _ = publish(params, key, restore.take());
            }
            let _ = self.0.0.sync_all();
            let _ = memory.0.0.sync_all();
        }
        result.map_err(WriteError::from)
    }
}
