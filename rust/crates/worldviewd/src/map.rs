//! Optional advisory corridor from the nearest aligned road. Never infer LOCKED from GPS.
//! Index mounts are immutable for the life of the process (replace by rename).
use crate::Tokens;
use rustix::mm::{mmap, munmap, MapFlags, ProtFlags};
use std::{fs::File, path::Path};
struct Table {
    address: *mut std::ffi::c_void,
    size: usize,
}
impl Table {
    fn open(path: &Path, size: usize) -> Option<Self> {
        let f = File::open(path).ok()?;
        if !f.metadata().ok()?.is_file()
            || f.metadata().ok()?.len() != size as u64
            || size == 0
            || size > isize::MAX as usize
        {
            return None;
        }
        // SAFETY: read-only private mapping of a checked regular index; dropped exactly once.
        let address = unsafe {
            mmap(
                std::ptr::null_mut(),
                size,
                ProtFlags::READ,
                MapFlags::PRIVATE,
                &f,
                0,
            )
        }
        .ok()?;
        Some(Self { address, size })
    }
    fn row<const N: usize>(&self, index: usize) -> Option<&[u8; N]> {
        let off = index.checked_mul(N)?;
        if off.checked_add(N)? > self.size {
            return None;
        }
        // SAFETY: byte-aligned row wholly within the mapping, borrow tied to self.
        Some(unsafe { &*self.address.cast::<u8>().add(off).cast::<[u8; N]>() })
    }
    fn i(&self, index: usize) -> Option<usize> {
        usize::try_from(i32::from_le_bytes(*self.row(index)?)).ok()
    }
}
impl Drop for Table {
    fn drop(&mut self) {
        // SAFETY: sole owner of the mapping.
        unsafe {
            let _ = munmap(self.address, self.size);
        }
    }
}
pub struct Index {
    grid: Table,
    post: Table,
    links: Table,
    points: Table,
    _other: Vec<Table>,
    pub hash: u64,
}
impl Index {
    pub fn open(dir: &Path, ext: &Path) -> Option<Self> {
        let manifest = std::fs::read(dir.join("manifest.json")).ok()?;
        let m: serde_json::Value = serde_json::from_slice(&manifest).ok()?;
        if m["schema"] != openpilot_jetlink::worldview::SCHEMA || m["version"] != 1 {
            return None;
        }
        let table =
            |name: &str| Table::open(&dir.join(name), m["files"][name].as_u64()?.try_into().ok()?);
        let mut extra = vec![table("edges.bin")?, table("osm.bin")?];
        let mut hash = crc32fast::hash(&manifest) as u64;
        if let Ok(bytes) = std::fs::read(ext.join("manifest.json")) {
            if let Ok(v) = serde_json::from_slice::<serde_json::Value>(&bytes) {
                if v["arms"] == 6921456 && m["official_rows"] == 1990585 {
                    if let (Some(a), Some(b)) = (
                        Table::open(&ext.join("arms.i32"), 6921456 * 32),
                        Table::open(&ext.join("lookup.i32"), 1990585 * 4),
                    ) {
                        extra.extend([a, b]);
                        hash |= (crc32fast::hash(&bytes) as u64) << 32;
                    }
                }
            }
        }
        Some(Self {
            grid: table("grid.bin")?,
            post: table("postings.bin")?,
            links: table("links.bin")?,
            points: table("points.bin")?,
            _other: extra,
            hash,
        })
    }
    fn cell(&self, key: i64) -> Option<(usize, usize)> {
        let (mut l, mut h) = (0, self.grid.size / 24);
        while l < h {
            let i = (l + h) / 2;
            let row = self.grid.row::<24>(i)?;
            let at = |k: usize| i64::from_le_bytes(row[k..k + 8].try_into().unwrap());
            match at(0).cmp(&key) {
                std::cmp::Ordering::Less => l = i + 1,
                std::cmp::Ordering::Greater => h = i,
                std::cmp::Ordering::Equal => {
                    return Some((at(8).try_into().ok()?, at(16).try_into().ok()?))
                }
            }
        }
        None
    }
    pub fn query(&self, t: &mut Tokens, lat: f64, lon: f64, bearing: f64) -> Option<i32> {
        if !(32. ..=40.).contains(&lat) || !(124. ..=132.).contains(&lon) || !bearing.is_finite() {
            return None;
        }
        let gx = ((lon - 127.) * 90000. / 256.).floor() as i64;
        let gy = ((lat - 36.) * 111000. / 256.).floor() as i64;
        let (s, c) = bearing.to_radians().sin_cos();
        let scale = 111320. * lat.to_radians().cos();
        let point = |i| -> Option<(f64, f64)> {
            let a = self.points.row::<8>(i)?;
            let x = (i32::from_le_bytes(a[..4].try_into().ok()?) as f64 * 1e-7 - lon) * scale;
            let y = (i32::from_le_bytes(a[4..].try_into().ok()?) as f64 * 1e-7 - lat) * 111000.;
            Some((x * s + y * c, -x * c + y * s))
        };
        let mut best = 10.;
        let mut selected = None;
        let (start, n) = self.cell((gx + 32768) * 65536 + gy + 32768)?;
        for j in start..start + n.min(1024) {
            let id = self.post.i(j)?;
            let a = 18 * id;
            if self.links.i(a + 6)? == 2 {
                continue;
            }
            let pos = self.links.i(a)?;
            let count = self.links.i(a + 1)?;
            if !(2..=512).contains(&count) {
                continue;
            }
            let mut prev = point(pos)?;
            for k in 1..count {
                let p = point(pos + k)?;
                let dx = p.0 - prev.0;
                let dy = p.1 - prev.1;
                let len = dx.hypot(dy);
                if len > 0.2 && dx > 0.96 * len {
                    let f = (-(prev.0 * dx + prev.1 * dy) / (len * len)).clamp(0., 1.);
                    let err = (prev.0 + f * dx).hypot(prev.1 + f * dy) + 3. * dy.abs() / len;
                    if err < best {
                        best = err;
                        selected = Some((id, pos, count))
                    }
                }
                prev = p;
            }
        }
        let (id, pos, n) = selected?;
        let mut coords: Vec<(f64, f64, f64)> = vec![];
        let mut dist = 0.;
        for i in pos..pos + n {
            let (x, y) = point(i)?;
            if !(-30. ..=150.).contains(&x) || y.abs() > 40. {
                continue;
            }
            if let Some(&(u, v, _)) = coords.last() {
                let len = (x - u).hypot(y - v);
                if len < 0.1 {
                    continue;
                }
                dist += len
            }
            coords.push((x, y, dist))
        }
        if dist < 5. {
            return None;
        }
        let mut row = [0.; 56];
        let mut k = 1;
        for j in 0..10 {
            let d = dist * j as f64 / 9.;
            while k + 1 < coords.len() && coords[k].2 < d {
                k += 1
            }
            let (x, y, l) = coords[k - 1];
            let (u, v, end) = coords[k];
            let dx = (u - x) / (end - l);
            let dy = (v - y) / (end - l);
            row[4 * j..4 * j + 4].copy_from_slice(&[
                (x + dx * (d - l)) as f32,
                (y + dy * (d - l)) as f32,
                dx as f32,
                dy as f32,
            ]);
        }
        row[40] = 3.3;
        row[49] = self.links.i(id * 18 + 4)? as f32 / 3.6;
        row[54] = 1.;
        row[55] = 2.;
        t.lane[3] = row;
        t.mask[3] = true;
        Some(id as i32)
    }
}
#[test]
fn missing_map() {
    assert!(Index::open(Path::new("/nonexistent/map"), Path::new("/nonexistent/ext")).is_none())
}
