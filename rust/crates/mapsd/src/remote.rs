//! Remote archives for `HybridTiles`: Mapbox Streets v8 tiles when a token
//! is set (as carrot), otherwise a PMTiles archive at a configured URL read
//! by byte ranges. carrot's other remote, comma's tile API, would send the
//! dongle to comma's servers and is not used.
use crate::{
    pmtiles::{PmTiles, Source},
    tiles::Remote,
    Error,
};
use flate2::read::GzDecoder;
use std::{io::Read, time::Duration};

const MAX_TILE_BYTES: u64 = 1 << 20;

fn agent(timeout: Duration) -> ureq::Agent {
    ureq::Agent::config_builder()
        .http_status_as_error(false)
        .timeout_global(Some(timeout))
        .max_redirects(5)
        .build()
        .into()
}

fn read_body(
    response: &mut ureq::http::Response<ureq::Body>,
    limit: u64,
) -> Result<Vec<u8>, Error> {
    let mut out = Vec::new();
    response
        .body_mut()
        .as_reader()
        .take(limit.saturating_add(1))
        .read_to_end(&mut out)
        .map_err(|e| Error::Remote(e.kind().to_string()))?;
    if out.len() as u64 > limit {
        return Err(Error::Remote("response exceeds its limit".into()));
    }
    Ok(out)
}

pub struct Mapbox {
    token: String,
    agent: ureq::Agent,
}

impl Mapbox {
    pub fn new(token: String) -> Self {
        Self {
            token: token.trim().to_owned(),
            agent: agent(Duration::from_secs(8)),
        }
    }
}

/// carrot 0bf62edd4: Mapbox may answer a gzip body; bound the decoded size
/// too (concatenated members included).
fn decoded(data: Vec<u8>) -> Result<Vec<u8>, Error> {
    if !data.starts_with(&[0x1f, 0x8b]) {
        return Ok(data);
    }
    let mut out = Vec::new();
    GzDecoder::new(data.as_slice())
        .take(MAX_TILE_BYTES + 1)
        .read_to_end(&mut out)
        .map_err(|_| Error::Remote("Mapbox tiles unavailable".into()))?;
    if out.len() as u64 > MAX_TILE_BYTES {
        return Err(Error::Remote("response exceeds its limit".into()));
    }
    Ok(out)
}

impl Remote for Mapbox {
    fn reconnect(&mut self) {
        self.agent = agent(Duration::from_secs(8));
    }

    fn version(&mut self) -> Result<Option<String>, Error> {
        Ok(None)
    }
    fn fetch(&mut self, z: u8, x: u64, y: u64) -> Result<Option<Vec<u8>>, Error> {
        let url = format!("https://api.mapbox.com/v4/mapbox.mapbox-streets-v8/{z}/{x}/{y}.mvt");
        // The token is a query parameter: keep the URL out of errors and logs.
        let mut response = self
            .agent
            .get(&url)
            .query("access_token", &self.token)
            .call()
            .map_err(|_| Error::Remote("Mapbox tiles unavailable".into()))?;
        match response.status().as_u16() {
            200 => Ok(Some(decoded(read_body(&mut response, MAX_TILE_BYTES)?)?)),
            // Streets v8 uses 404 for an empty tile. It still covers this part of the map.
            404 => Ok(Some(Vec::new())),
            status => Err(Error::Remote(format!("Mapbox tiles answered {status}"))),
        }
    }
}

/// A PMTiles archive read by HTTP range requests.
pub struct HttpRange {
    url: String,
    size: u64,
    etag: String,
    header: Option<Vec<u8>>,
    agent: ureq::Agent,
}

// A 206 with the right body length can still cover a different part of the map.
fn range_total(value: &str, first: u64, last: u64) -> Option<u64> {
    let (unit, range) = value.trim().split_once(' ')?;
    if !unit.eq_ignore_ascii_case("bytes") {
        return None;
    }
    let (span, size) = range.trim().split_once('/')?;
    let (start, end) = span.split_once('-')?;
    let size = size.parse::<u64>().ok()?;
    if start.parse::<u64>().ok()? != first || end.parse::<u64>().ok()? != last {
        return None;
    }
    (first <= last && last < size).then_some(size)
}

impl HttpRange {
    pub fn open(url: &str) -> Result<Self, Error> {
        let mut source = Self {
            url: url.to_owned(),
            size: 0,
            etag: String::new(),
            header: None,
            agent: agent(Duration::from_secs(10)),
        };
        // PmTiles::open reads this same header immediately after learning the size.
        source.header = Some(source.range(0, 127)?);
        Ok(source)
    }

    fn range(&mut self, offset: u64, length: u64) -> Result<Vec<u8>, Error> {
        let last = length
            .checked_sub(1)
            .and_then(|n| offset.checked_add(n))
            .ok_or(Error::Format("invalid map archive range"))?;
        if self.size != 0 && last >= self.size {
            return Err(Error::Format("range outside map archive"));
        }
        let mut request = self
            .agent
            .get(&self.url)
            .header("Range", &format!("bytes={offset}-{last}"))
            .header("Accept-Encoding", "identity");
        if !self.etag.is_empty() {
            request = request.header("If-Match", &self.etag);
        }
        let mut response = request
            .call()
            .map_err(|_| Error::Remote("map archive unavailable".into()))?;
        let status = response.status().as_u16();
        if status != 206 {
            return Err(Error::Remote(format!(
                "map archive range answered {status}"
            )));
        }
        let total = response
            .headers()
            .get("Content-Range")
            .and_then(|v| v.to_str().ok())
            .and_then(|v| range_total(v, offset, last))
            .ok_or_else(|| Error::Remote("invalid map archive range".into()))?;
        let etag = response
            .headers()
            .get("ETag")
            .and_then(|v| v.to_str().ok())
            .unwrap_or_default();
        let resized = self.size != 0 && total != self.size;
        if resized || (!self.etag.is_empty() && etag != self.etag.as_str()) {
            return Err(Error::Remote("map archive changed during read".into()));
        }
        if self.etag.is_empty() {
            etag.clone_into(&mut self.etag);
        }
        let data = read_body(&mut response, length)?;
        if data.len() as u64 != length {
            return Err(Error::Remote("truncated map archive range".into()));
        }
        self.size = total;
        Ok(data)
    }
}

impl Source for HttpRange {
    fn size(&self) -> u64 {
        self.size
    }
    fn read(&mut self, offset: u64, length: u64) -> Result<Vec<u8>, Error> {
        if length == 0 {
            return Ok(Vec::new());
        }
        if let Some(header) = self.header.take() {
            if offset == 0 && length == header.len() as u64 {
                return Ok(header);
            }
        }
        self.range(offset, length)
    }
}

pub struct Archive {
    url: String,
    archive: Option<PmTiles<HttpRange>>,
}

impl Archive {
    pub fn new(url: String) -> Self {
        Self { url, archive: None }
    }
    fn open(&mut self) -> Result<&mut PmTiles<HttpRange>, Error> {
        if self.archive.is_none() {
            self.archive = Some(PmTiles::open(HttpRange::open(&self.url)?)?);
        }
        Ok(self.archive.as_mut().expect("opened"))
    }
}

impl Remote for Archive {
    fn reconnect(&mut self) {
        self.archive = None;
    }

    /// A new ETag (a newer build at the same URL) is a new version.
    fn version(&mut self) -> Result<Option<String>, Error> {
        // Reopen to learn the current ETag; directories are re-read for it.
        self.archive = None;
        let archive = self.open()?;
        Ok(Some(archive.source.etag_or_size()))
    }
    fn fetch(&mut self, z: u8, x: u64, y: u64) -> Result<Option<Vec<u8>>, Error> {
        let result = self.open()?.get(z, x, y);
        if result.is_err() {
            self.archive = None;
        }
        result
    }
}

impl HttpRange {
    fn etag_or_size(&self) -> String {
        if self.etag.is_empty() {
            format!("size{}", self.size)
        } else {
            self.etag.clone()
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_the_requested_archive_bytes_can_be_used() {
        assert_eq!(range_total("bytes 0-126/500", 0, 126), Some(500));
        assert_eq!(range_total("Bytes 127-499/500", 127, 499), Some(500));
        for value in [
            "bytes 1-127/500",
            "bytes 0-125/500",
            "bytes 0-126/126",
            "bytes 0-126/*",
            "bytes */500",
            "items 0-126/500",
        ] {
            assert_eq!(range_total(value, 0, 126), None, "{value}");
        }
    }

    #[test]
    fn opening_an_archive_reuses_the_header_read_for_its_size() {
        let mut source = HttpRange {
            url: String::new(),
            size: 200,
            etag: "map".into(),
            header: Some(vec![42; 127]),
            agent: agent(Duration::from_secs(1)),
        };
        assert_eq!(source.read(0, 127).unwrap(), vec![42; 127]);
        assert!(source.header.is_none());
        assert!(source.read(199, 2).is_err());
        assert!(source.read(u64::MAX, 2).is_err());
    }
}
