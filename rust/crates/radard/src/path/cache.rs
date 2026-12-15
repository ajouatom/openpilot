use super::{geometry::Geometry, PathKey, Projection};
use crate::Error;
use serde::{Deserialize, Serialize};
use std::{cell::RefCell, collections::VecDeque, rc::Rc};

#[derive(Clone, Deserialize, Serialize)]
pub struct GeometryEntry {
    path: Vec<[f64; 2]>,
    value: Geometry,
}

#[derive(Clone, Deserialize, Serialize)]
pub struct ProjectionEntry {
    path: Vec<[f64; 2]>,
    x: f64,
    y: f64,
    value: Projection,
}

#[derive(Clone, Default, Deserialize, Serialize)]
pub struct Snapshot {
    pub geometry: Vec<GeometryEntry>,
    pub projection: Vec<ProjectionEntry>,
}

// All projections of one model path share its coordinates. The serialized
// snapshot retains the original owned arrays and oldest-to-newest ordering.
struct CachedProjection {
    path: PathKey,
    x: f64,
    y: f64,
    value: Projection,
}

#[derive(Default)]
struct Cache {
    geometry: Vec<(PathKey, Rc<Geometry>)>,
    projection: VecDeque<CachedProjection>,
}

// The source module LRU spans owners and equates signed-zero keys while
// retaining the first computed value. The serial daemon has one policy thread.
thread_local! {
    static CACHE: RefCell<Cache> = const { RefCell::new(Cache { geometry: Vec::new(), projection: VecDeque::new() }) };
}

impl Cache {
    fn geometry(&mut self, path: &PathKey) -> Rc<Geometry> {
        if let Some(index) = self.geometry.iter().position(|(key, _)| key == path) {
            let entry = self.geometry.remove(index);
            let value = Rc::clone(&entry.1);
            self.geometry.push(entry);
            return value;
        }
        let value = Rc::new(Geometry::new(path));
        if self.geometry.len() == 8 {
            self.geometry.remove(0);
        }
        self.geometry.push((path.clone(), Rc::clone(&value)));
        value
    }

    fn project(&mut self, path: &PathKey, x: f64, y: f64) -> Projection {
        let hit = self
            .projection
            .iter()
            .position(|entry| entry.x == x && entry.y == y && &entry.path == path);
        if let Some(entry) = hit.and_then(|i| self.projection.remove(i)) {
            let value = entry.value;
            self.projection.push_back(entry);
            return value;
        }
        let value = self.geometry(path).project(x, y);
        if self.projection.len() == 256 {
            self.projection.pop_front();
        }
        self.projection.push_back(CachedProjection {
            path: path.clone(),
            x,
            y,
            value,
        });
        value
    }
}

pub(super) fn project(path: &PathKey, x: f64, y: f64) -> Projection {
    CACHE.with_borrow_mut(|cache| cache.project(path, x, y))
}

pub(super) fn at(path: &PathKey, distance: f64, offset: f64) -> [f64; 2] {
    CACHE.with_borrow_mut(|cache| cache.geometry(path).at(distance, offset))
}

pub fn snapshot() -> Snapshot {
    CACHE.with_borrow(|cache| Snapshot {
        geometry: cache
            .geometry
            .iter()
            .map(|(path, value)| GeometryEntry {
                path: path.to_vec(),
                value: (**value).clone(),
            })
            .collect(),
        projection: cache
            .projection
            .iter()
            .map(|entry| ProjectionEntry {
                path: entry.path.to_vec(),
                x: entry.x,
                y: entry.y,
                value: entry.value,
            })
            .collect(),
    })
}

pub fn restore(snapshot: Snapshot) -> Result<(), Error> {
    if snapshot.geometry.len() > 8
        || snapshot.projection.len() > 256
        || snapshot
            .geometry
            .iter()
            .any(|entry| !entry.path.is_empty() && entry.value.points.is_empty())
    {
        return Err(Error::Contract("invalid source path cache snapshot"));
    }
    CACHE.with_borrow_mut(|cache| {
        cache.geometry = snapshot
            .geometry
            .into_iter()
            .map(|entry| (entry.path.into(), Rc::new(entry.value)))
            .collect();
        cache.projection = snapshot
            .projection
            .into_iter()
            .map(|entry| CachedProjection {
                path: entry.path.into(),
                x: entry.x,
                y: entry.y,
                value: entry.value,
            })
            .collect();
    });
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::{restore, snapshot, Snapshot, CACHE};
    use crate::path::Path;
    use std::sync::Arc;

    #[test]
    fn projections_share_the_path_and_preserve_lru_order_on_restore() {
        restore(Snapshot::default()).unwrap();
        let points = [[0., 0.], [300., 0.]];
        let path = Path::new(&points).unwrap();
        for x in 0..256 {
            path.project(f64::from(x), 1.);
        }
        CACHE.with_borrow(|cache| {
            assert_eq!(cache.geometry.len(), 1);
            assert_eq!(cache.projection.len(), 256);
            for entry in &cache.projection {
                assert!(Arc::ptr_eq(&entry.path, &path.key));
            }
        });
        let other = Path::new(&[[-0., 0.], [300., 0.]]).unwrap();
        let hit = other.project(-0., 1.);
        path.project(256., 1.);
        let saved = snapshot();
        assert_eq!(saved.projection.len(), 256);
        assert_eq!(saved.projection[0].x, 2.);
        assert_eq!(saved.projection[254].x.to_bits(), 0.0_f64.to_bits());
        assert_eq!(saved.projection[255].x, 256.);
        assert_eq!(saved.projection[254].path.as_slice(), &points);
        restore(Snapshot::default()).unwrap();
        restore(saved).unwrap();
        assert_eq!(path.project(0., 1.).d_path.to_bits(), hit.d_path.to_bits());
        let restored = snapshot();
        assert_eq!(restored.projection.len(), 256);
        assert_eq!(restored.projection[255].x, 0.);
        assert_eq!(restored.projection[254].x, 256.);
        restore(Snapshot::default()).unwrap();
    }
}
