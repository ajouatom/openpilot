//! Page through the locally available ancestry of a pinned installation.
use super::{Git, snapshot::Base};
use carrot_protocol::{
    ErrorCode,
    update::{GitCommit, HistoryPage, HistoryRequest},
};
use sha2::{Digest, Sha256};
use std::{
    path::Path,
    time::{Duration, Instant},
};

const PAGE_SIZE: usize = 50;
const MAX_RECORD: usize = 512 * 1024;
const MAX_SCAN: usize = 64 * 1024 * 1024;

fn cursor(base: &Base, request: &HistoryRequest, offset: u32) -> String {
    let mut digest = Sha256::new();
    digest.update(base.identity);
    digest.update(offset.to_le_bytes());
    digest.update(request.date.as_bytes());
    digest.update([0]);
    digest.update(request.query.as_bytes());
    format!("{:x}", digest.finalize())
}

pub(in crate::update) fn history(
    root: &Path,
    request: &HistoryRequest,
) -> Result<HistoryPage, ErrorCode> {
    if !matches!(request.head.len(), 40 | 64)
        || !request.head.bytes().all(|c| c.is_ascii_hexdigit())
        || request.offset > i32::MAX as u32
        || request.cursor.as_ref().is_some_and(|c| {
            request.offset == 0 || c.len() != 64 || !c.bytes().all(|b| b.is_ascii_hexdigit())
        })
        || request.query.chars().count() > 128
        || (!request.date.is_empty() && !valid_date(&request.date))
    {
        return Err(ErrorCode::InvalidRequest);
    }

    let base = Base::capture(root).map_err(|_| ErrorCode::Unavailable)?;
    // Clients predating cursors can still send the original offset-only request.
    if !base.head.eq_ignore_ascii_case(&request.head)
        || request
            .cursor
            .as_ref()
            .is_some_and(|c| *c != cursor(&base, request, request.offset))
    {
        return Err(ErrorCode::Conflict);
    }

    let git = Git {
        root,
        scratch: None,
        deadline: Instant::now() + Duration::from_secs(15),
    };
    let mut page = HistoryPage {
        commits: Vec::with_capacity(PAGE_SIZE),
        next_offset: None,
        next_cursor: None,
        shallow: base.shallow,
    };
    let terms: Vec<_> = request
        .query
        .split_whitespace()
        .map(|word| {
            let word = word.to_lowercase();
            let day = word.replace(['.', '/'], "-");
            (word, day)
        })
        .collect();
    // Offsets count raw log entries, including non-matches. A sparse query
    // makes just one pass per request, regardless of the distance to a hit.
    let mut index = request.offset;
    let mut pending = Vec::new();
    let mut remaining = MAX_SCAN;
    git.local_stream(
        &[
            "log",
            "--no-show-signature",
            "--no-decorate",
            "--no-notes",
            "--no-color",
            "--no-patch",
            "--encoding=UTF-8",
            "-z",
            "--format=tformat:%H%x09%cI%x09%s",
            &format!("--skip={index}"),
            &base.head,
            "--",
        ],
        |chunk| {
            remaining = remaining.checked_sub(chunk.len()).ok_or(())?;
            for part in chunk.split_inclusive(|b| *b == 0) {
                if pending.len() + part.len() > MAX_RECORD {
                    return Err(());
                }
                pending.extend_from_slice(part);
                if part.last() != Some(&0) {
                    continue;
                }
                pending.pop();
                let commit = matched(&pending, &request.date, &terms)?;
                pending.clear();
                if let Some(commit) = commit {
                    if page.commits.len() == PAGE_SIZE {
                        page.next_offset = Some(index);
                        page.next_cursor = Some(cursor(&base, request, index));
                        return Ok(false);
                    }
                    page.commits.push(commit);
                }
                index = index.checked_add(1).ok_or(())?;
            }
            Ok(true)
        },
    )
    .map_err(|_| ErrorCode::Unavailable)?;
    if !pending.is_empty() {
        return Err(ErrorCode::Unavailable);
    }
    if Base::capture(root).map_err(|_| ErrorCode::Unavailable)? != base {
        return Err(ErrorCode::Conflict);
    }
    Ok(page)
}

fn matched(record: &[u8], date: &str, terms: &[(String, String)]) -> Result<Option<GitCommit>, ()> {
    let text = String::from_utf8_lossy(record);
    let mut fields = text.splitn(3, '\t');
    let hash = fields.next().ok_or(())?;
    let committed_at = fields.next().ok_or(())?;
    let day = committed_at.get(..10).ok_or(())?;
    let subject = fields.next().ok_or(())?;
    if !date.is_empty() && day != date {
        return Ok(None);
    }
    if !terms.is_empty() {
        let title = subject.to_lowercase();
        if !terms.iter().all(|(word, normalized)| {
            hash.contains(word) || title.contains(word) || day.contains(normalized)
        }) {
            return Ok(None);
        }
    }
    Ok(Some(GitCommit {
        hash: hash.to_owned(),
        committed_at: committed_at.to_owned(),
        message: subject
            .chars()
            .filter(|c| !c.is_control())
            .take(500)
            .collect(),
    }))
}

fn valid_date(date: &str) -> bool {
    if date.len() != 10
        || !date.bytes().enumerate().all(|(i, byte)| match i {
            4 | 7 => byte == b'-',
            _ => byte.is_ascii_digit(),
        })
    {
        return false;
    }
    let number = |part: &str| part.parse::<u32>().unwrap_or(0);
    let year = number(&date[..4]);
    let leap = year.is_multiple_of(400) || (year.is_multiple_of(4) && !year.is_multiple_of(100));
    let last = match number(&date[5..7]) {
        2 if leap => 29,
        2 => 28,
        4 | 6 | 9 | 11 => 30,
        1 | 3 | 5 | 7 | 8 | 10 | 12 => 31,
        _ => 0,
    };
    year > 0 && (1..=last).contains(&number(&date[8..]))
}

#[cfg(test)]
mod tests;
