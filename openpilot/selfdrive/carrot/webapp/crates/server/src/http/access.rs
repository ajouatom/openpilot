//! In-process grants only. There is no ambient login, cookie or device bootstrap.
use std::{
    net::SocketAddr,
    sync::{Arc, Mutex},
    time::{Duration, Instant},
};

use axum::{
    Extension,
    extract::{Request, State},
    http::{HeaderMap, HeaderValue, Method, StatusCode, header},
    middleware::{self, Next},
    response::Response,
    routing::MethodRouter,
};
use carrot_protocol::{ErrorCode, Role, SessionInfo};
use subtle::ConstantTimeEq;

use super::{RequestId, failure};

#[cfg(test)]
mod tests;

const CSRF: &str = "x-carrot-csrf";
const MAX_SESSIONS: usize = 32;
const MAX_LIFETIME: Duration = Duration::from_secs(60 * 60);

#[derive(Clone, Copy)]
pub enum VehicleState {
    Unknown,
    Moving,
    Parked,
}

#[derive(Clone, Copy)]
pub enum Policy {
    Public,
    Read,
    Revoke,
    Maintenance,
}

// Do not derive Debug or Serialize for credentials or the session store.
#[derive(Clone)]
pub struct Credentials {
    pub authorization: HeaderValue,
    pub csrf: HeaderValue,
}

struct Entry {
    credentials: Credentials,
    role: Role,
    expires: Instant,
}

#[derive(Clone)]
pub struct Access {
    host: String,
    origin: String,
    entries: Arc<Mutex<Vec<Entry>>>,
    vehicle: Arc<dyn Fn() -> VehicleState + Send + Sync>,
}

fn secret(prefix: &str) -> Result<HeaderValue, ErrorCode> {
    let mut bytes = [0u8; 32];
    getrandom::fill(&mut bytes).map_err(|_| ErrorCode::Unavailable)?;
    let mut text = String::from(prefix);
    for byte in bytes {
        use std::fmt::Write;
        write!(text, "{byte:02x}").expect("String writes are infallible");
    }
    let mut value = HeaderValue::from_str(&text).map_err(|_| ErrorCode::Unavailable)?;
    value.set_sensitive(true);
    Ok(value)
}

fn single<'a>(headers: &'a HeaderMap, key: &str) -> Result<Option<&'a HeaderValue>, ErrorCode> {
    let mut values = headers.get_all(key).iter();
    let first = values.next();
    if values.next().is_some() {
        return Err(ErrorCode::Forbidden);
    }
    Ok(first)
}

impl Access {
    /// Bind to the actual listening authority. Never trust forwarded headers.
    pub fn new(bound: SocketAddr) -> Self {
        let host = bound.to_string();
        Self {
            origin: format!("http://{}", host.strip_suffix(":80").unwrap_or(&host)),
            host,
            entries: Arc::default(),
            vehicle: Arc::new(|| VehicleState::Unknown),
        }
    }

    pub fn with_vehicle_state(
        mut self,
        read: impl Fn() -> VehicleState + Send + Sync + 'static,
    ) -> Self {
        self.vehicle = Arc::new(read);
        self
    }

    /// Only a trusted local caller can grant a role. Never bind this as a route.
    pub fn grant(&self, role: Role, ttl: Duration) -> Result<Credentials, ErrorCode> {
        if ttl.is_zero() || ttl > MAX_LIFETIME {
            return Err(ErrorCode::InvalidRequest);
        }
        let credentials = Credentials {
            authorization: secret("Bearer ")?,
            csrf: secret("")?,
        };
        let mut entries = self.entries.lock().map_err(|_| ErrorCode::Unavailable)?;
        let now = Instant::now();
        entries.retain(|e| e.expires > now);
        if entries.len() >= MAX_SESSIONS {
            return Err(ErrorCode::Unavailable);
        }
        entries.push(Entry {
            credentials: credentials.clone(),
            role,
            expires: now + ttl,
        });
        Ok(credentials)
    }

    pub fn guard(&self, policy: Policy, route: MethodRouter) -> MethodRouter {
        route.route_layer(middleware::from_fn_with_state(
            (self.clone(), policy),
            enforce,
        ))
    }

    fn check(&self, policy: Policy, request: &Request) -> Result<Option<SessionInfo>, ErrorCode> {
        let headers = request.headers();
        let read = matches!(*request.method(), Method::GET | Method::HEAD);
        let origin = single(headers, "origin")?;
        let host = single(headers, "host")?.and_then(|h| h.to_str().ok());
        let matches_bound =
            |value: &str| value == self.host || self.host.strip_suffix(":80") == Some(value);
        let public_read = matches!(policy, Policy::Public) && read;
        if !host.is_some_and(matches_bound)
            || request
                .uri()
                .authority()
                .is_some_and(|a| !matches_bound(a.as_str()))
            || origin.is_some_and(|value| value != self.origin.as_str())
            || single(headers, "sec-fetch-site")?
                .is_some_and(|site| !(site == "same-origin" || (public_read && site == "none")))
            || (!read && origin.is_none())
        {
            return Err(ErrorCode::Forbidden);
        }
        match policy {
            Policy::Public if read => return Ok(None),
            Policy::Read if read => {}
            Policy::Revoke if *request.method() == Method::DELETE => {}
            Policy::Maintenance
                if matches!(
                    *request.method(),
                    Method::POST | Method::PUT | Method::PATCH | Method::DELETE
                ) => {}
            _ => return Err(ErrorCode::Forbidden),
        }

        let bearer = single(headers, "authorization")?.ok_or(ErrorCode::Unauthorized)?;
        let mut entries = self.entries.lock().map_err(|_| ErrorCode::Unavailable)?;
        let now = Instant::now();
        entries.retain(|e| e.expires > now);
        let index = entries
            .iter()
            .position(|entry| {
                entry
                    .credentials
                    .authorization
                    .as_bytes()
                    .ct_eq(bearer.as_bytes())
                    .into()
            })
            .ok_or(ErrorCode::Unauthorized)?;
        let entry = &entries[index];
        if !read {
            let provided = single(headers, CSRF)?.ok_or(ErrorCode::Forbidden)?;
            if !bool::from(entry.credentials.csrf.as_bytes().ct_eq(provided.as_bytes())) {
                return Err(ErrorCode::Forbidden);
            }
        }
        let info = SessionInfo {
            role: entry.role,
            expires_in_seconds: (entry.expires - now).as_secs(),
        };
        if matches!(policy, Policy::Revoke) {
            entries.swap_remove(index);
        }
        drop(entries);
        if matches!(policy, Policy::Maintenance)
            && (info.role != Role::Admin || !matches!((self.vehicle)(), VehicleState::Parked))
        {
            return Err(ErrorCode::Forbidden);
        }
        Ok(Some(info))
    }
}

async fn enforce(
    State((access, policy)): State<(Access, Policy)>,
    Extension(id): Extension<RequestId>,
    mut request: Request,
    next: Next,
) -> Response {
    let result = access.check(policy, &request);
    // Prevent credentials from reaching downstream handlers or diagnostics.
    for key in ["authorization", CSRF, "cookie", "proxy-authorization"] {
        request.headers_mut().remove(key);
    }
    match result {
        Ok(info) => {
            if let Some(info) = info {
                request.extensions_mut().insert(info);
            }
            next.run(request).await
        }
        Err(ErrorCode::Unauthorized) => {
            let mut response = failure(id, StatusCode::UNAUTHORIZED, ErrorCode::Unauthorized);
            response
                .headers_mut()
                .insert(header::WWW_AUTHENTICATE, HeaderValue::from_static("Bearer"));
            response
        }
        Err(ErrorCode::Unavailable) => {
            failure(id, StatusCode::SERVICE_UNAVAILABLE, ErrorCode::Unavailable)
        }
        Err(_) => failure(id, StatusCode::FORBIDDEN, ErrorCode::Forbidden),
    }
}
