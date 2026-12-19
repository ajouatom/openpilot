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

/// The web page sends each boundary with its browser's UTC offset
/// (`2026-12-11T13:24:00+09:00`). Without one (an older cached page) the time
/// is KST, as that page labels it.
fn kst() -> FixedOffset {
    FixedOffset::east_opt(9 * 3600).expect("valid KST offset")
}

fn utc_offset(value: &str) -> Option<FixedOffset> {
    let bytes = value.as_bytes();
    // `+` arrives as a space when a client sends it unescaped in a query.
    let sign = match bytes.first()? {
        b'+' | b' ' => 1,
        b'-' => -1,
        _ => return None,
    };
    if bytes.len() != 6 || bytes[3] != b':' {
        return None;
    }
    let digits = |range: std::ops::Range<usize>| -> Option<i32> {
        let text = value.get(range)?;
        text.bytes()
            .all(|byte| byte.is_ascii_digit())
            .then(|| text.parse().ok())?
    };
    let (hours, minutes) = (digits(1..3)?, digits(4..6)?);
    if hours > 14 || minutes >= 60 {
        return None;
    }
    FixedOffset::east_opt(sign * (hours * 3600 + minutes * 60))
}

fn boundary(value: &str) -> Option<(NaiveDateTime, FixedOffset)> {
    match value.len() {
        16 | 19 => Some((local_time(value)?, kst())),
        22 | 25 => {
            let (time, offset) = value.split_at(value.len() - 6);
            Some((local_time(time)?, utc_offset(offset)?))
        }
        _ => None,
    }
}

fn zone_label(offset: FixedOffset) -> String {
    if offset == kst() {
        return "KST".into();
    }
    let seconds = offset.local_minus_utc();
    let sign = if seconds < 0 { '-' } else { '+' };
    let minutes = seconds.unsigned_abs() / 60;
    format!("UTC{sign}{:02}{:02}", minutes / 60, minutes % 60)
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
            start.as_deref().and_then(boundary),
            end.as_deref().and_then(boundary),
        ) else {
            return Err(Failure::http(400, "invalid date or time"));
        };
        let (start_epoch, end_epoch) = (
            start.0.and_local_timezone(start.1).unwrap().timestamp(),
            end.0.and_local_timezone(end.1).unwrap().timestamp(),
        );
        if start_epoch >= end_epoch {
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
        Ok(Self {
            requested: Bounds {
                start_epoch,
                end_epoch,
            },
            kinds,
            filename: format!(
                "carrot-{}_{}-{}.tar",
                start.0.format("%Y%m%d-%H%M%S"),
                end.0.format("%Y%m%d-%H%M%S"),
                zone_label(start.1)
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
