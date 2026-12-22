use carrot_protocol::mapbox::MapboxCheck;
use serde::Deserialize;
use std::time::Duration;
use ureq::{Agent, Error, config::ConfigBuilder, http::StatusCode, typestate::AgentScope};

// Use a fixed, short route. No location or destination from the device is sent.
const DIRECTIONS: &str = concat!(
    "https://api.mapbox.com/directions/v5/mapbox/driving-traffic/",
    "126.9780,37.5665;126.9790,37.5675"
);
const MAX_REPLY: u64 = 4096;

pub(super) fn check(token: &str) -> MapboxCheck {
    request(&config().build().into(), token)
}

fn config() -> ConfigBuilder<AgentScope> {
    Agent::config_builder()
        .user_agent("CarrotPilot Mapbox token check")
        .https_only(true)
        .proxy(None)
        .max_redirects(0)
        .http_status_as_error(false)
        .timeout_connect(Some(Duration::from_secs(3)))
        .timeout_global(Some(Duration::from_secs(8)))
}

#[derive(Deserialize)]
struct Reply {
    code: String,
}

fn request(agent: &Agent, token: &str) -> MapboxCheck {
    // Keep the public-only guard at the outbound boundary as well as in the handler.
    if !token.starts_with("pk.") {
        return MapboxCheck::Invalid;
    }
    let mut response = match agent
        .get(DIRECTIONS)
        .query("access_token", token)
        .query("overview", "false")
        .query("steps", "false")
        .query("geometries", "geojson")
        .call()
    {
        Ok(response) => response,
        Err(error) => return transport_error(error),
    };
    match response.status() {
        StatusCode::UNAUTHORIZED | StatusCode::FORBIDDEN => return MapboxCheck::Rejected,
        StatusCode::TOO_MANY_REQUESTS => return MapboxCheck::RateLimited,
        StatusCode::OK => {}
        _ => return MapboxCheck::Unavailable,
    }
    let bytes = match response
        .body_mut()
        .with_config()
        .limit(MAX_REPLY)
        .read_to_vec()
    {
        Ok(bytes) => bytes,
        Err(error) => return transport_error(error),
    };
    match serde_json::from_slice::<Reply>(&bytes) {
        Ok(reply) if reply.code.eq_ignore_ascii_case("ok") => MapboxCheck::Valid,
        _ => MapboxCheck::Unavailable,
    }
}

fn transport_error(error: Error) -> MapboxCheck {
    match error {
        Error::ConnectionFailed | Error::HostNotFound | Error::Timeout(_) | Error::Io(_) => {
            MapboxCheck::Offline
        }
        _ => MapboxCheck::Unavailable,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ureq::{
        Body, SendBody,
        http::{Request, Response},
        middleware::MiddlewareNext,
    };

    const PUBLIC: &str = "pk.fixture-only&steps=true";

    fn fixture(status: u16, body: &str) -> Agent {
        let body = body.to_owned();
        config()
            .middleware(move |request: Request<SendBody>, _: MiddlewareNext| {
                // Terminate at the in-memory middleware, before DNS or any socket.
                assert_eq!(request.method(), "GET");
                assert_eq!(
                    request.uri().to_string(),
                    format!(
                        "{DIRECTIONS}?access_token=pk.fixture-only%26steps%3Dtrue\
                             &overview=false&steps=false&geometries=geojson"
                    )
                );
                Ok(Response::builder()
                    .status(status)
                    .body(Body::builder().data(body.as_str()))?)
            })
            .build()
            .into()
    }

    #[test]
    fn sends_only_public_keys_and_requires_a_bounded_directions_success() {
        use MapboxCheck::*;
        let agent = fixture(200, r#"{"code":"Ok","routes":[]}"#);
        assert_eq!(request(&agent, "sk.fixture-only-no-egress"), Invalid);
        assert_eq!(request(&agent, PUBLIC), Valid);
        for (status, expected) in [
            (401, Rejected),
            (403, Rejected),
            (429, RateLimited),
            (302, Unavailable),
            (503, Unavailable),
        ] {
            assert_eq!(request(&fixture(status, "upstream text"), PUBLIC), expected);
        }
        for body in ["invalid", "{}", r#"{"code":"NoRoute"}"#] {
            assert_eq!(request(&fixture(200, body), PUBLIC), Unavailable);
        }
        let oversized = format!(
            r#"{{"code":"Ok","extra":"{}"}}"#,
            "x".repeat(MAX_REPLY as usize)
        );
        assert_eq!(request(&fixture(200, &oversized), PUBLIC), Unavailable);
        assert_eq!(transport_error(Error::HostNotFound), Offline);
    }
}
