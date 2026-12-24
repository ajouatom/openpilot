//! Cache only the names in realdata. Finalizing a recording doesn't touch
//! realdata itself, so each view locates the newest completed segment afresh.
use super::{Catalog, Directory, Error, SourceKind, Writers, source_time};
use rustix::fs::{AtFlags, Dir, FileType, statat};
use std::collections::BTreeMap;
use std::fs::Metadata;
use std::hash::{DefaultHasher, Hash, Hasher};
use std::os::unix::fs::MetadataExt;
use std::path::Path;
use std::time::{Duration, Instant};

// Legacy date names sort lexically before modern loggerd RouteCount values.
fn creation_key(route: &str) -> Result<Option<u32>, Error> {
    let (prefix, suffix) = route.split_once("--").ok_or(Error::Invalid)?;
    if prefix.len() == 8
        && suffix.len() == 10
        && prefix
            .bytes()
            .chain(suffix.bytes())
            .all(|b| b.is_ascii_hexdigit())
    {
        return u32::from_str_radix(prefix, 16)
            .map(Some)
            .map_err(|_| Error::Invalid);
    }
    let format = b"YYYY-MM-DD--HH-MM-SS";
    if route.len() == format.len()
        && route.bytes().zip(format).all(|(b, &part)| {
            if part == b'-' {
                b == b'-'
            } else {
                b.is_ascii_digit()
            }
        })
    {
        return Ok(None);
    }
    Err(Error::Invalid)
}

fn parse(name: &str) -> Result<(&str, Option<u32>, u32), Error> {
    let (route, index) = name.rsplit_once("--").ok_or(Error::Invalid)?;
    if !index.bytes().all(|b| b.is_ascii_digit()) {
        return Err(Error::Invalid);
    }
    Ok((
        route,
        creation_key(route)?,
        index.parse().map_err(|_| Error::Invalid)?,
    ))
}

pub fn segment_index(segment: &str) -> Result<u32, Error> {
    parse(segment).map(|(_, _, index)| index)
}

pub fn valid_segment(segment: &str) -> bool {
    parse(segment).is_ok()
}

pub(super) fn valid_route(route: &str) -> bool {
    creation_key(route).is_ok()
}

#[derive(Hash, PartialEq, Eq, PartialOrd, Ord)]
pub(super) struct Name {
    pub index: u32,
    pub segment: String,
}

struct Group {
    // Prefix up to the previous route. The visible tail changes independently of the root.
    prior: DefaultHasher,
    route: String,
    names: Vec<Name>,
}

pub(super) struct Index {
    metadata: Metadata,
    built: Instant,
    groups: Vec<Group>,
}

impl Index {
    fn fresh(&self, now: &Metadata) -> bool {
        let old = &self.metadata;
        self.built.elapsed() < Duration::from_secs(300)
            && old.dev() == now.dev()
            && old.ino() == now.ino()
            && old.len() == now.len()
            && old.nlink() == now.nlink()
            && old.mtime() == now.mtime()
            && old.mtime_nsec() == now.mtime_nsec()
            && old.ctime() == now.ctime()
            && old.ctime_nsec() == now.ctime_nsec()
    }

    fn scan(root: &Directory, metadata: Metadata) -> Result<Self, Error> {
        let mut routes = BTreeMap::new();
        for entry in Dir::read_from(&root.0).map_err(|_| Error::Unavailable)? {
            let entry = entry.map_err(|_| Error::Unavailable)?;
            let Ok(name) = entry.file_name().to_str() else {
                continue;
            };
            let Ok((route, key, index)) = parse(name) else {
                continue;
            };
            match entry.file_type() {
                FileType::Directory => (),
                FileType::Unknown
                    if statat(&root.0, name, AtFlags::SYMLINK_NOFOLLOW).is_ok_and(|st| {
                        FileType::from_raw_mode(st.st_mode) == FileType::Directory
                    }) => {}
                _ => continue,
            }
            routes
                .entry((key, route.to_owned()))
                .or_insert_with(Vec::new)
                .push(Name {
                    index,
                    segment: name.to_owned(),
                });
        }
        let mut hash = DefaultHasher::new();
        let groups: Vec<_> = routes
            .into_iter()
            .map(|((_, route), mut names)| {
                names.sort_unstable();
                let prior = hash.clone();
                names.hash(&mut hash);
                Group {
                    route,
                    names,
                    prior,
                }
            })
            .collect();
        Ok(Self {
            metadata,
            built: Instant::now(),
            groups,
        })
    }
}

// Paging a finished trip must survive other trips starting and stopping.
pub(super) fn segment_revision(names: &[Name]) -> String {
    let mut hash = DefaultHasher::new();
    names.hash(&mut hash);
    format!("{:016x}", hash.finish())
}

pub(super) const EMPTY_REVISION: &str = "empty";

pub(super) struct View<'a> {
    pub root: Directory,
    pub writers: Writers,
    groups: &'a [Group],
    last_count: usize,
}

impl Catalog {
    pub(super) fn view(&mut self) -> Result<View<'_>, Error> {
        let root = Directory::open(&self.root).map_err(|err| match err {
            crate::ReadError::MissingFile => Error::Missing,
            _ => Error::Unavailable,
        })?;
        let metadata = root.0.metadata().map_err(|_| Error::Unavailable)?;
        if self
            .index
            .as_ref()
            .is_none_or(|index| !index.fresh(&metadata))
        {
            self.index = Some(Index::scan(&root, metadata)?);
        }
        let index = self.index.as_ref().unwrap();
        let writers = Writers::default();
        let mut groups = index.groups.as_slice();
        let mut last_count = 0;
        while let Some((group, rest)) = groups.split_last() {
            if let Some(last) = group.names.iter().rposition(|name| {
                root.child(Path::new(&name.segment)).is_ok_and(|dir| {
                    SourceKind::Rlog
                        .names()
                        .iter()
                        .any(|name| source_time(&dir, name).is_some())
                        && !writers.active(&dir)
                })
            }) {
                last_count = last + 1;
                break;
            }
            groups = rest;
        }
        Ok(View {
            root,
            writers,
            groups,
            last_count,
        })
    }
}

impl View<'_> {
    pub fn revision(&self) -> String {
        let Some(group) = self.groups.last() else {
            return EMPTY_REVISION.into();
        };
        let mut hash = group.prior.clone();
        group.names[..self.last_count].hash(&mut hash);
        format!("{:016x}", hash.finish())
    }

    pub fn groups(&self) -> impl ExactSizeIterator<Item = (&str, &[Name])> {
        self.groups.iter().rev().enumerate().map(|(i, group)| {
            let names = if i == 0 {
                &group.names[..self.last_count]
            } else {
                &group.names
            };
            (group.route.as_str(), names)
        })
    }

    pub fn route(&self, route: &str) -> Result<&[Name], Error> {
        self.groups()
            .find(|(key, _)| *key == route)
            .map(|(_, names)| names)
            .ok_or(Error::Missing)
    }
}

impl Catalog {
    pub(super) fn segment(&mut self, segment: &str) -> Result<(Directory, Writers), Error> {
        let (route, _, index) = parse(segment)?;
        let view = self.view()?;
        let names = view.route(route)?;
        names
            .binary_search_by(|name| (name.index, name.segment.as_str()).cmp(&(index, segment)))
            .map_err(|_| Error::Missing)?;
        let dir = view.root.child(Path::new(segment));
        Ok((dir.map_err(|_| Error::Missing)?, view.writers))
    }
}
