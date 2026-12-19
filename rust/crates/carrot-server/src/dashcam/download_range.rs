use super::{
    catalog::Bounds,
    pages,
    recordings::{self, Folder},
    Failure, Service,
};
use crate::Value;
use chrono::{FixedOffset, NaiveDateTime, Timelike};
use serde::Serialize;
use std::collections::BTreeMap;

const RANGE_KINDS: [&str; 3] = ["road", "wide", "rlog"];

pub(super) struct Query {
    pub(super) requested: Bounds,
    kinds: Vec<&'static str>,
    pub(super) filename: String,
}

fn local_time(value: &str) -> Option<NaiveDateTime> {
    let format = match value.len() {
        16 => "%Y-%m-%dT%H:%M",
        19 => "%Y-%m-%dT%H:%M:%S",
        _ => return None,
    };
    let valid = value.bytes().enumerate().all(|(index, byte)| match index {
        4 | 7 => byte == b'-',
        10 => byte == b'T',
        13 | 16 => byte == b':',
        _ => byte.is_ascii_digit(),
    });
    if !valid || value.starts_with("0000") {
        return None;
    }
    let time = NaiveDateTime::parse_from_str(value, format).ok()?;
    (time.nanosecond() == 0).then_some(time)
}

impl Query {
    pub(super) fn parse(raw: &str) -> Result<Self, Failure> {
        let mut start = None;
        let mut end = None;
        let mut chosen = [false; RANGE_KINDS.len()];
        let mut bad_kind = false;
        for (key, value) in url::form_urlencoded::parse(raw.as_bytes()) {
            match key.as_ref() {
                "start" if start.is_none() => start = Some(value),
                "end" if end.is_none() => end = Some(value),
                "start" | "end" => return Err(Failure::http(400, "duplicate time boundary")),
                "kind" => {
                    if let Some(index) = RANGE_KINDS.iter().position(|&kind| kind == value) {
                        chosen[index] = true;
                    } else {
                        bad_kind = true;
                    }
                }
                _ => {}
            }
        }
        let (Some(start), Some(end)) = (
            start.as_deref().and_then(local_time),
            end.as_deref().and_then(local_time),
        ) else {
            return Err(Failure::http(400, "invalid KST date or time"));
        };
        if start >= end {
            return Err(Failure::http(400, "end must be after start"));
        }
        let kinds: Vec<_> = RANGE_KINDS
            .into_iter()
            .zip(chosen)
            .filter_map(|(kind, chosen)| chosen.then_some(kind))
            .collect();
        if bad_kind || kinds.is_empty() {
            return Err(Failure::http(400, "choose road, wide or rlog"));
        }
        let kst = FixedOffset::east_opt(9 * 3600).expect("valid KST offset");
        Ok(Self {
            requested: Bounds {
                start_epoch: start.and_local_timezone(kst).unwrap().timestamp(),
                end_epoch: end.and_local_timezone(kst).unwrap().timestamp(),
            },
            kinds,
            filename: format!(
                "carrot-{}_{}-KST.tar",
                start.format("%Y%m%d-%H%M%S"),
                end.format("%Y%m%d-%H%M%S")
            ),
        })
    }
}

#[derive(Serialize)]
pub(super) struct Segment {
    pub(super) segment: String,
    #[serde(flatten)]
    bounds: Bounds,
    pub(super) files: BTreeMap<&'static str, &'static str>,
    pub(super) missing: Vec<&'static str>,
}

#[derive(Serialize)]
#[serde(rename_all = "camelCase")]
pub(super) struct Plan {
    requested: Bounds,
    pub(super) kinds: Vec<&'static str>,
    pub(super) segments: Vec<Segment>,
    included: Vec<Bounds>,
    gaps: Vec<Bounds>,
    untimed_count: usize,
    missing: BTreeMap<&'static str, usize>,
    pub(super) file_count: usize,
    pub(super) bytes: u64,
}

impl Plan {
    pub(super) fn build(service: &Service, query: Query) -> Result<Self, Failure> {
        let mut plan = Self {
            requested: query.requested,
            kinds: query.kinds,
            segments: Vec::new(),
            included: Vec::new(),
            gaps: Vec::new(),
            untimed_count: 0,
            missing: BTreeMap::new(),
            file_count: 0,
            bytes: 0,
        };
        for route in service.cached_routes()? {
            let names: Vec<_> = pages::segments(&route)?
                .iter()
                .filter(|name| {
                    name.string()
                        .is_ok_and(|name| recordings::valid_segment(&name))
                })
                .cloned()
                .collect();
            let times = service.catalog.timed_segments(&names, &Value::Null)?;
            plan.untimed_count += names.len() - times.len();
            for (name, bounds) in times {
                if bounds.start_epoch >= plan.requested.end_epoch
                    || bounds.end_epoch <= plan.requested.start_epoch
                {
                    continue;
                }
                let segment = name.string().map_err(crate::Error::from)?;
                let mut files = BTreeMap::new();
                if let Ok(folder) = Folder::completed(&service.root, &segment) {
                    for &kind in &plan.kinds {
                        if let Some((name, size)) = folder.select(kind) {
                            files.insert(kind, name);
                            plan.bytes += size;
                        }
                    }
                }
                let missing = plan
                    .kinds
                    .iter()
                    .copied()
                    .filter(|kind| !files.contains_key(kind))
                    .collect();
                plan.segments.push(Segment {
                    segment,
                    bounds,
                    files,
                    missing,
                });
            }
        }
        plan.segments.sort_unstable_by(|left, right| {
            (
                left.bounds.start_epoch,
                left.bounds.end_epoch,
                &left.segment,
            )
                .cmp(&(
                    right.bounds.start_epoch,
                    right.bounds.end_epoch,
                    &right.segment,
                ))
        });
        plan.summarize();
        Ok(plan)
    }

    pub(super) fn summarize(&mut self) {
        self.missing = self.kinds.iter().map(|&kind| (kind, 0)).collect();
        self.included.clear();
        self.gaps.clear();
        self.file_count = 0;
        let mut cursor = self.requested.start_epoch;
        for segment in &self.segments {
            for &kind in &segment.missing {
                *self.missing.entry(kind).or_default() += 1;
            }
            self.file_count += segment.files.len();
            if segment.files.is_empty() {
                continue;
            }
            let bounds = segment.bounds;
            if let Some(last) = self
                .included
                .last_mut()
                .filter(|last| bounds.start_epoch <= last.end_epoch)
            {
                last.end_epoch = last.end_epoch.max(bounds.end_epoch);
            } else {
                self.included.push(bounds);
            }
            if bounds.start_epoch > cursor {
                self.gaps.push(Bounds {
                    start_epoch: cursor,
                    end_epoch: bounds.start_epoch,
                });
            }
            cursor = cursor.max(bounds.end_epoch);
        }
        if cursor < self.requested.end_epoch {
            self.gaps.push(Bounds {
                start_epoch: cursor,
                end_epoch: self.requested.end_epoch,
            });
        }
    }
}

#[derive(Serialize)]
pub(super) struct Omission {
    pub(super) segment: String,
    pub(super) kind: &'static str,
    pub(super) file: &'static str,
}

#[derive(Serialize)]
#[serde(rename_all = "camelCase")]
pub(super) struct Manifest {
    #[serde(flatten)]
    pub(super) plan: Plan,
    pub(super) omitted_while_streaming: Vec<Omission>,
}
