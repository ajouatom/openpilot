use super::{Dashcam, DashcamKind, ErrorCode, Response, archive};
use carrot_protocol::dashcam::DashcamDownloadPreview;
use serde::{Deserialize, de::value::StrDeserializer};

struct Selection {
    revision: String,
    all: bool,
    ids: Vec<String>,
    stamp: Option<String>,
    kinds: Vec<DashcamKind>,
}

// The only non-alphanumeric character in any value is the list separator.
// Accept it both literally and encoded by URLSearchParams.
fn parse(query: Option<String>, attachment: bool) -> Option<Selection> {
    let query = query?.replace("%2C", ",").replace("%2c", ",");
    let (mut revision, mut all, mut ids, mut stamp) = (None, None, None, None);
    let mut kinds = Vec::new();
    for field in query.split('&') {
        let (key, value) = field.split_once('=')?;
        if value.is_empty() {
            return None;
        }
        match key {
            "revision" if revision.is_none() => revision = Some(value.to_owned()),
            "all" if all.is_none() => all = Some(value.parse::<bool>().ok()?),
            "ids" if ids.is_none() => {
                let list: Vec<_> = value.split(',').map(String::from).collect();
                if list
                    .iter()
                    .any(|id| id.is_empty() || !id.bytes().all(|b| b.is_ascii_digit()))
                {
                    return None;
                }
                ids = Some(list);
            }
            "stamp" if attachment && stamp.is_none() => stamp = Some(value.to_owned()),
            "kinds" if attachment && kinds.is_empty() => {
                for token in value.split(',') {
                    let kind = DashcamKind::deserialize(
                        StrDeserializer::<serde::de::value::Error>::new(token),
                    )
                    .ok()?;
                    if kinds.contains(&kind) {
                        return None;
                    }
                    kinds.push(kind);
                }
            }
            _ => return None,
        }
    }
    if (!all? && ids.is_none()) || (attachment && (stamp.is_none() || kinds.is_empty())) {
        return None;
    }
    Some(Selection {
        revision: revision?,
        all: all?,
        ids: ids.unwrap_or_default(),
        stamp,
        kinds,
    })
}

pub(super) async fn preview(
    source: Dashcam,
    route: String,
    query: Option<String>,
) -> Result<DashcamDownloadPreview, ErrorCode> {
    let q = parse(query, false).ok_or(ErrorCode::InvalidRequest)?;
    let plan = source
        .download_plan(route, q.revision, q.all, q.ids)
        .await?;
    Ok(Dashcam::preview_download(plan))
}

pub(super) async fn attachment(
    source: Dashcam,
    route: String,
    query: Option<String>,
    head: bool,
) -> Result<Response, ErrorCode> {
    let q = parse(query, true).ok_or(ErrorCode::InvalidRequest)?;
    let stamp = q.stamp.ok_or(ErrorCode::InvalidRequest)?;
    let plan = source
        .download_plan(route, q.revision, q.all, q.ids)
        .await?;
    archive::serve(Dashcam::selected_files(plan, &stamp, &q.kinds)?, head)
}
