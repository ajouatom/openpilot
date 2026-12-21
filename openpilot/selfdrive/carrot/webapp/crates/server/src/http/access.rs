//! Local HTTP origin and vehicle-state checks.
use std::{net::SocketAddr, sync::Arc};

use axum::{
    Extension,
    extract::{Request, State},
    http::{HeaderMap, HeaderValue, Method, StatusCode},
    middleware::{self, Next},
    response::Response,
    routing::MethodRouter,
};
use carrot_protocol::ErrorCode;

use super::{RequestId, failure};

#[cfg(test)]
mod tests;

#[derive(Clone, Copy)]
pub enum VehicleState {
    Unknown,
    Moving,
    Parked,
}

#[derive(Clone, Copy)]
pub(super) enum Policy {
    Read,
    Stream,
    Maintenance,
}

#[derive(Clone)]
pub struct Access {
    host: String,
    origin: String,
    vehicle: Arc<dyn Fn() -> VehicleState + Send + Sync>,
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

    pub(super) fn guard(&self, policy: Policy, route: MethodRouter) -> MethodRouter {
        route.route_layer(middleware::from_fn_with_state(
            (self.clone(), policy),
            enforce,
        ))
    }

    pub(super) fn parked(&self) -> bool {
        matches!((self.vehicle)(), VehicleState::Parked)
    }

    fn check(&self, policy: Policy, request: &Request) -> Result<(), ErrorCode> {
        let headers = request.headers();
        let read = matches!(*request.method(), Method::GET | Method::HEAD);
        let origin = single(headers, "origin")?;
        let host = single(headers, "host")?.and_then(|h| h.to_str().ok());
        let matches_bound =
            |value: &str| value == self.host || self.host.strip_suffix(":80") == Some(value);
        if !host.is_some_and(matches_bound)
            || request
                .uri()
                .authority()
                .is_some_and(|a| !matches_bound(a.as_str()))
            || origin.is_some_and(|value| value != self.origin.as_str())
            || single(headers, "sec-fetch-site")?
                .is_some_and(|site| !(site == "same-origin" || (read && site == "none")))
            || (!read && origin.is_none())
        {
            return Err(ErrorCode::Forbidden);
        }
        match policy {
            Policy::Read if read => Ok(()),
            Policy::Stream if request.method() == Method::GET && origin.is_some() => Ok(()),
            Policy::Maintenance
                if matches!(
                    *request.method(),
                    Method::POST | Method::PUT | Method::PATCH | Method::DELETE
                ) && self.parked() =>
            {
                Ok(())
            }
            _ => Err(ErrorCode::Forbidden),
        }
    }
}

async fn enforce(
    State((access, policy)): State<(Access, Policy)>,
    Extension(id): Extension<RequestId>,
    mut request: Request,
    next: Next,
) -> Response {
    if let Err(code) = access.check(policy, &request) {
        return failure(id, StatusCode::FORBIDDEN, code);
    }
    for key in ["authorization", "cookie", "proxy-authorization"] {
        request.headers_mut().remove(key);
    }
    next.run(request).await
}
