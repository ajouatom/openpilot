use super::transport::{self, Failure};
use carrot_protocol::mapbox::MapboxCheck;
use serde::Deserialize;
use ureq::Agent;

// Use a fixed, short route. No location or destination from the device is sent.
const DIRECTIONS: &str = concat!(
    "https://api.mapbox.com/directions/v5/mapbox/driving-traffic/",
    "126.9780,37.5665;126.9790,37.5675"
);
const MAX_REPLY: u64 = 4096;
const USER_AGENT: &str = "CarrotPilot Mapbox token check";

pub(super) fn check(token: &str) -> MapboxCheck {
    request(&transport::config(USER_AGENT).build().into(), token)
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
    let response = agent
        .get(DIRECTIONS)
        .query("access_token", token)
        .query("overview", "false")
        .query("steps", "false")
        .query("geometries", "geojson")
        .call();
    let bytes = match transport::body(response, MAX_REPLY) {
        Ok(bytes) => bytes,
        Err(Failure::Rejected) => return MapboxCheck::Rejected,
        Err(Failure::RateLimited) => return MapboxCheck::RateLimited,
        Err(Failure::Offline) => return MapboxCheck::Offline,
        Err(Failure::Unavailable) => return MapboxCheck::Unavailable,
    };
    match serde_json::from_slice::<Reply>(&bytes) {
        Ok(reply) if reply.code.eq_ignore_ascii_case("ok") => MapboxCheck::Valid,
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
        transport::config(USER_AGENT)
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
        let offline = transport::config(USER_AGENT)
            .middleware(|_: Request<SendBody>, _: MiddlewareNext| Err(ureq::Error::HostNotFound))
            .build()
            .into();
        assert_eq!(request(&offline, PUBLIC), Offline);
    }
}
