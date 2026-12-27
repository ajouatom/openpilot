use super::{super::update::component, *};
use crate::feeds::Format;
use cereal_bridge::{FEEDS, Feed};
use serde_json::json;

type Refused = (StatusCode, String);

pub(super) fn readings() -> impl Iterator<Item = DataService> {
    Feed::readings().map(|(_, feed)| DataService {
        name: feed.name.into(),
        max_hz: (1000 / feed.interval().as_millis()) as u16,
    })
}

struct Wanted {
    feeds: Vec<usize>,
    format: Format,
    hz: Option<u16>,
    hello: String,
}

pub(super) fn ask(id: RequestId, hub: &FeedHub, request: Ask, ws: Upgrade) -> Response {
    let wanted = match request {
        Ask::Data(query) => match data(query.as_deref()) {
            Some(wanted) => wanted,
            None => return failure(id, StatusCode::BAD_REQUEST, ErrorCode::InvalidRequest),
        },
        request => match legacy(request) {
            Ok(wanted) => wanted,
            Err(refused) => return refused.into_response(),
        },
    };
    let Ok(ws) = ws else {
        return failure(id, StatusCode::BAD_REQUEST, ErrorCode::InvalidRequest);
    };
    hub.open(&wanted.feeds, wanted.format, wanted.hz, wanted.hello, ws)
        .unwrap_or_else(|| failure(id, StatusCode::SERVICE_UNAVAILABLE, ErrorCode::Unavailable))
}

fn value(query: &str, name: &str) -> Option<String> {
    query
        .split('&')
        .filter_map(|pair| pair.split_once('='))
        .find(|(key, _)| *key == name)
        .and_then(|(_, value)| component(value))
}

fn names(query: Option<&str>) -> Vec<String> {
    let list = value(query.unwrap_or_default(), "services").unwrap_or_default();
    let names = list.split(',').map(str::trim);
    names
        .filter(|name| !name.is_empty())
        .map(str::to_owned)
        .collect()
}

fn once(names: &mut Vec<String>) {
    let all = std::mem::take(names);
    for name in all {
        if !names.contains(&name) {
            names.push(name);
        }
    }
}

/// The places of all these names, or the names that are not offered.
fn find(names: &[String], offered: impl Fn(&Feed) -> bool) -> Result<Vec<usize>, String> {
    let place = |name: &String| {
        Feed::readings()
            .find(|(_, feed)| feed.name == name && offered(feed))
            .map(|(index, _)| index)
    };
    let unknown: Vec<_> = names
        .iter()
        .filter(|name| place(name).is_none())
        .map(String::as_str)
        .collect();
    if unknown.is_empty() {
        Ok(names.iter().filter_map(place).collect())
    } else {
        Err(unknown.join(","))
    }
}

fn data(query: Option<&str>) -> Option<Wanted> {
    let query = query.unwrap_or_default();
    let mut services = names(Some(query));
    once(&mut services);
    let (format, name) = match value(query, "format").as_deref() {
        None | Some("json") => (Format::Json, "json"),
        Some("raw") => (Format::Named, "raw"),
        Some(_) => return None,
    };
    let hz = match value(query, "hz") {
        Some(hz) => Some(hz.parse().ok().filter(|hz| (1..=100).contains(hz))?),
        None => None,
    };
    if services.is_empty() {
        return None;
    }
    Some(Wanted {
        feeds: find(&services, |_| true).ok()?,
        format,
        hz,
        hello: json!({"type":"hello","protocol_version":1,"format":name,"services":services})
            .to_string(),
    })
}

/// Greetings and refusals word for word as the earlier web sent them.
fn legacy(request: Ask) -> Result<Wanted, Refused> {
    let missing = |text: &str| (StatusCode::BAD_REQUEST, text.to_owned());
    let unknown = |text: String| (StatusCode::NOT_FOUND, text);
    let wanted = |feeds, format, hello| {
        Ok(Wanted {
            feeds,
            format,
            hz: None,
            hello,
        })
    };
    match request {
        Ask::Raw(name) => {
            let names = [name.trim().to_owned()];
            let feeds = find(&names, |_| true)
                .map_err(|name| unknown(format!("unknown raw service: {name}")))?;
            let hello = format!(
                r#"{{"type":"hello","service":"{}","protocolVersion":1,"mode":"raw-capnp-relay","wireFormat":"cereal-event-capnp"}}"#,
                names[0]
            );
            wanted(feeds, Format::Event, hello)
        }
        Ask::Multiplex(query) => {
            let names = names(query.as_deref());
            if names.is_empty() {
                return Err(missing("missing raw services"));
            }
            let feeds = find(&names, |_| true)
                .map_err(|names| unknown(format!("unknown raw services: {names}")))?;
            let hello = format!(
                r#"{{"type":"hello","services":{},"protocolVersion":1,"mode":"raw-capnp-multiplex-relay","wireFormat":"service-name+capnp-frame"}}"#,
                json!(names)
            );
            wanted(feeds, Format::Named, hello)
        }
        Ask::Compact(query) => {
            let mut names = names(query.as_deref());
            if names.is_empty() {
                return Err(missing("missing compact state services"));
            }
            let feeds = find(&names, Feed::has_compact)
                .map_err(|names| unknown(format!("unknown compact state services: {names}")))?;
            once(&mut names);
            let hello = format!(
                r#"{{"mode":"carrot-state-v1","services":{}}}"#,
                json!(names)
            );
            wanted(feeds, Format::Compact, hello)
        }
        Ask::Camera(name) if name.trim() == "road" => {
            let feeds = (0..FEEDS.len()).filter(|index| FEEDS[*index].pictures());
            let hello = r#"{"type":"hello","camera":"road","mode":"direct-encode-relay"}"#;
            wanted(feeds.collect(), Format::Road, hello.to_owned())
        }
        Ask::Camera(name) => Err(unknown(format!("unknown camera: {}", name.trim()))),
        Ask::Data(_) => unreachable!("handled by data"),
    }
}
