use super::super::destination::valid;
use super::transport::{self, Failure};
use carrot_protocol::destination::{
    Destination, DestinationPlace, DestinationResults, SearchStatus,
};
use serde::Deserialize;
use serde_json::value::RawValue;
use std::{
    sync::Mutex,
    time::{Duration, Instant},
};
use ureq::Agent;

const FORWARD: &str = "https://api.mapbox.com/search/geocode/v6/forward";
const USER_AGENT: &str = "CarrotPilot Mapbox destination search";
const MAX_REPLY: u64 = 1024 * 1024;
const LIMIT: usize = 5;

pub(in crate::http::settings) fn search(public_token: &str, query: &str) -> DestinationResults {
    static LAST_START: Mutex<Option<Instant>> = Mutex::new(None);
    let agent = transport::config(USER_AGENT).build().into();
    request(&agent, &LAST_START, public_token, query)
}

fn failure(status: SearchStatus) -> DestinationResults {
    DestinationResults {
        status,
        results: Vec::new(),
    }
}

fn request(
    agent: &Agent,
    last_start: &Mutex<Option<Instant>>,
    token: &str,
    query: &str,
) -> DestinationResults {
    if token.is_empty() {
        return failure(SearchStatus::Missing);
    }
    if !carrot_platform::MapboxKey::Public.accepts(token) {
        return failure(SearchStatus::Rejected);
    }

    // Hold through the blocking request. Rejected retries never extend the cooldown.
    let Ok(mut start) = last_start.try_lock() else {
        return failure(SearchStatus::RateLimited);
    };
    let now = Instant::now();
    if start.is_some_and(|time| now.duration_since(time) < Duration::from_secs(1)) {
        return failure(SearchStatus::RateLimited);
    }
    *start = Some(now);

    let response = agent
        .get(FORWARD)
        .query("q", query)
        .query("access_token", token)
        .query("limit", LIMIT.to_string())
        .query("autocomplete", "false")
        .query("permanent", "false")
        .call();
    let bytes = match transport::body(response, MAX_REPLY) {
        Ok(bytes) => bytes,
        Err(Failure::Rejected) => return failure(SearchStatus::Rejected),
        Err(Failure::RateLimited) => return failure(SearchStatus::RateLimited),
        Err(Failure::Offline) => return failure(SearchStatus::Offline),
        Err(Failure::Unavailable) => return failure(SearchStatus::Unavailable),
    };
    match parse(&bytes, query) {
        Some(results) => DestinationResults {
            status: SearchStatus::Ok,
            results,
        },
        None => failure(SearchStatus::Unavailable),
    }
}

#[derive(Deserialize)]
struct Reply<'a> {
    #[serde(borrow)]
    features: Vec<&'a RawValue>,
}

#[derive(Deserialize)]
struct Feature {
    geometry: Geometry,
    #[serde(default)]
    properties: Properties,
}

#[derive(Deserialize)]
struct Geometry {
    coordinates: Vec<f64>,
}

#[derive(Default, Deserialize)]
struct Properties {
    full_address: Option<String>,
    name: Option<String>,
    place_formatted: Option<String>,
}

fn label(text: Option<String>) -> Option<String> {
    let text = text?;
    let text = text.trim();
    (!text.is_empty()).then(|| {
        text.chars()
            .take(carrot_platform::Destination::PLACE_NAME_LIMIT)
            .collect()
    })
}

fn parse(bytes: &[u8], query: &str) -> Option<Vec<DestinationPlace>> {
    let reply: Reply = serde_json::from_slice(bytes).ok()?;
    let mut results = Vec::new();
    for feature in reply.features.into_iter().take(LIMIT) {
        let feature: Feature = serde_json::from_str(feature.get()).ok()?;
        let [longitude, latitude, ..] = feature.geometry.coordinates.as_slice() else {
            return None;
        };
        let properties = feature.properties;
        let full = label(properties.full_address);
        let name = label(properties.name);
        let place = Destination {
            latitude: *latitude,
            longitude: *longitude,
            place_name: full
                .clone()
                .or_else(|| name.clone())
                .or_else(|| label(Some(query.to_owned())))?,
        };
        if !valid(&place) {
            return None;
        }
        let name = name.unwrap_or_else(|| place.place_name.clone());
        results.push(DestinationPlace {
            latitude: place.latitude,
            longitude: place.longitude,
            address: label(properties.place_formatted)
                .or(full)
                .filter(|address| *address != name),
            name,
            place_name: place.place_name,
            distance_m: None,
        });
    }
    Some(results)
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;
    use ureq::{
        Body, SendBody,
        http::{Request, Response},
        middleware::MiddlewareNext,
    };

    const PUBLIC: &str = "pk.fixture-only&limit=8";
    const QUERY: &str = "서울&limit=9";

    fn fixture(status: u16, body: &str) -> Agent {
        let body = body.to_owned();
        transport::config(USER_AGENT)
            .middleware(move |request: Request<SendBody>, _: MiddlewareNext| {
                assert_eq!(request.method(), "GET");
                assert_eq!(
                    request.uri().to_string(),
                    format!(
                        "{FORWARD}?q=%EC%84%9C%EC%9A%B8%26limit%3D9\
                         &access_token=pk.fixture-only%26limit%3D8\
                         &limit=5&autocomplete=false&permanent=false"
                    )
                );
                Ok(Response::builder()
                    .status(status)
                    .body(Body::builder().data(body.as_str()))?)
            })
            .build()
            .into()
    }

    fn run(status: u16, body: &str) -> DestinationResults {
        request(&fixture(status, body), &Mutex::new(None), PUBLIC, QUERY)
    }

    #[test]
    fn bounds_features_and_normalizes_coordinates_and_names() {
        let geometry = json!({"coordinates": [126.9, 37.5, 0]});
        let long = "역".repeat(300);
        let body = json!({"features": [
            {"geometry": geometry, "properties": {"full_address": "역, 주소", "name": "역", "place_formatted": "주소"}},
            {"geometry": geometry, "properties": {"full_address": "", "name": "역"}},
            {"geometry": geometry},
            {"geometry": geometry, "properties": {"name": long}},
            {"geometry": geometry, "properties": {"full_address": "주소", "name": "역"}},
            null
        ]});
        let reply = run(200, &body.to_string());
        assert_eq!(reply.status, SearchStatus::Ok);
        let places = reply.results;
        assert_eq!(places.len(), 5);
        assert_eq!((places[0].latitude, places[0].longitude), (37.5, 126.9));
        assert_eq!(places[0].place_name, "역, 주소");
        assert_eq!(places[0].name, "역");
        assert_eq!(places[0].address.as_deref(), Some("주소"));
        assert_eq!(places[1].place_name, "역");
        assert_eq!(places[1].address, None);
        assert_eq!(places[2].place_name, QUERY);
        assert_eq!(places[2].name, QUERY);
        assert_eq!(places[3].place_name, "역".repeat(256));
        assert_eq!(places[4].address.as_deref(), Some("주소"));
        assert!(places.iter().all(|place| place.distance_m.is_none()));
    }

    #[test]
    fn rejects_nonpublic_keys_and_throttles_inflight_and_recent_searches() {
        use SearchStatus::*;
        let agent = fixture(200, r#"{"features":[]}"#);
        let last_start = Mutex::new(None);
        let call = |token| request(&agent, &last_start, token, QUERY).status;
        assert_eq!(call(""), Missing);
        assert_eq!(call("sk.fixture-only-no-egress"), Rejected);
        assert_eq!(call("pk.short"), Rejected);
        let inflight = last_start.lock().unwrap();
        assert_eq!(call(PUBLIC), RateLimited);
        drop(inflight);
        assert_eq!(call(PUBLIC), Ok);
        assert_eq!(call(PUBLIC), RateLimited);
        *last_start.lock().unwrap() = Some(Instant::now() - Duration::from_secs(1));
        assert_eq!(call(PUBLIC), Ok);
    }

    #[test]
    fn fails_closed_on_bad_replies_without_partial_results() {
        for (status, expected) in [
            (401, SearchStatus::Rejected),
            (403, SearchStatus::Rejected),
            (429, SearchStatus::RateLimited),
            (302, SearchStatus::Unavailable),
            (503, SearchStatus::Unavailable),
        ] {
            let reply = run(status, "upstream error");
            assert_eq!(reply.status, expected);
            assert!(reply.results.is_empty());
        }
        let oversized = format!(
            r#"{{"features":[],"x":"{}"}}"#,
            "x".repeat(MAX_REPLY as usize)
        );
        let reserved = json!({"features": [{
            "geometry": {"coordinates": [0, 1]},
            "properties": {"name": "External Navi"}
        }]})
        .to_string();
        for body in [
            oversized.as_str(),
            reserved.as_str(),
            "invalid",
            "{}",
            r#"{"features":null}"#,
            r#"{"features":[{"geometry":{"coordinates":[1,2]}},{}]}"#,
            r#"{"features":[{"geometry":{"coordinates":[0]}}]}"#,
            r#"{"features":[{"geometry":{"coordinates":[0,86]}}]}"#,
            r#"{"features":[{"geometry":{"coordinates":[181,0]}}]}"#,
            r#"{"features":[{"geometry":{"coordinates":[0,"1"]}}]}"#,
            r#"{"features":[{"geometry":{"coordinates":[0,1]},"properties":{"name":1}}]}"#,
        ] {
            let reply = run(200, body);
            assert_eq!(reply.status, SearchStatus::Unavailable);
            assert!(reply.results.is_empty());
        }
        let offline = transport::config(USER_AGENT)
            .middleware(|_: Request<SendBody>, _: MiddlewareNext| Err(ureq::Error::HostNotFound))
            .build()
            .into();
        let reply = request(&offline, &Mutex::new(None), PUBLIC, QUERY);
        assert_eq!(reply.status, SearchStatus::Offline);
        assert!(reply.results.is_empty());
    }
}
