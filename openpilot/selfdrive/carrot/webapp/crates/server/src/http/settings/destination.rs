use super::*;
#[cfg(unix)]
use carrot_platform::{MapboxKey, navigation::Preview};
#[cfg(unix)]
use carrot_protocol::destination::Destination;
use carrot_protocol::destination::{DestinationPatch, DestinationSearch};
#[cfg(any(unix, feature = "openapi"))]
use carrot_protocol::destination::{DestinationResults, DestinationState};

pub(in crate::http) const DESTINATION: &str = "/api/v1/navigation/destination";
pub(in crate::http) const DESTINATION_SEARCH: &str = "/api/v1/navigation/search";
pub(in crate::http) const NAVIGATION_PREVIEW: &str = "/api/v1/navigation/map.png";

#[cfg(unix)]
fn local(place: &Destination) -> carrot_platform::Destination {
    carrot_platform::Destination {
        latitude: place.latitude,
        longitude: place.longitude,
        place_name: place.place_name.clone(),
    }
}

#[cfg(unix)]
pub(super) fn valid(place: &Destination) -> bool {
    local(place).valid()
}

#[cfg(unix)]
impl SettingsSource {
    fn navigation_root(&self, write: bool) -> Result<(&std::path::Path, &str), ErrorCode> {
        let root = if write {
            self.writer(Writer::Destination)
        } else {
            self.root.as_deref()
        }
        .ok_or(ErrorCode::Unavailable)?;
        Ok((
            root.navigation.as_deref().ok_or(ErrorCode::Unavailable)?,
            &root.prefix,
        ))
    }

    /// Only used for straight-line distances shown in this UI. Never sent to Mapbox.
    fn position(&self, memory: &Params) -> Option<carrot_platform::Destination> {
        let parked = matches!(self.params().ok()?.setting_int("IsOnroad"), Ok(0));
        memory.last_position(!parked)
    }

    fn destination(&self, patch: Option<DestinationPatch>) -> Result<DestinationState, ErrorCode> {
        let (shared, prefix) = self.navigation_root(patch.is_some())?;
        let memory =
            Params::open(&shared.join("params"), prefix).map_err(|_| ErrorCode::Unavailable)?;
        let params = self.params()?;
        let key_configured = params
            .mapbox_status(MapboxKey::Public)
            .is_ok_and(|s| s.configured);
        let state = match patch {
            None => params
                .destination(&memory)
                .map_err(|_| ErrorCode::Unavailable)?,
            Some(change) => {
                let place = change.destination.as_ref().map(local);
                if change.expected.is_empty() || place.as_ref().is_some_and(|p| !p.valid()) {
                    return Err(ErrorCode::InvalidRequest);
                }
                params
                    .write_destination(&memory, &change.expected, place)
                    .map_err(write_error)?
            }
        };
        let distance_m = state
            .destination
            .as_ref()
            .and_then(|place| Some(place.distance_m(&self.position(&memory)?)));
        Ok(DestinationState {
            distance_m,
            destination: state.destination.map(|place| Destination {
                latitude: place.latitude,
                longitude: place.longitude,
                place_name: place.place_name,
            }),
            revision: state.revision,
            has_waypoints: state.has_waypoints,
            invalid_destination: state.invalid_destination,
            key_configured,
        })
    }

    fn search(&self, input: DestinationSearch) -> Result<DestinationResults, ErrorCode> {
        let (shared, prefix) = self.navigation_root(true)?;
        let query = input.query.trim();
        if !(2..=200).contains(&query.chars().count()) || query.contains(char::is_control) {
            return Err(ErrorCode::InvalidRequest);
        }
        let token = self
            .params()?
            .mapbox_token(MapboxKey::Public)
            .map_err(|_| ErrorCode::Unavailable)?;
        let mut found = mapbox::search(token.as_deref().unwrap_or_default(), query);
        if let Some(here) = Params::open(&shared.join("params"), prefix)
            .ok()
            .and_then(|memory| self.position(&memory))
        {
            for place in &mut found.results {
                let there = carrot_platform::Destination {
                    latitude: place.latitude,
                    longitude: place.longitude,
                    place_name: String::new(),
                };
                place.distance_m = Some(there.distance_m(&here));
            }
        }
        Ok(found)
    }

    fn preview(&self) -> Result<Preview, ErrorCode> {
        let (shared, _) = self.navigation_root(true)?;
        let onroad = matches!(self.params()?.setting_int("IsOnroad"), Ok(1));
        carrot_platform::navigation::preview(shared, onroad).map_err(|_| ErrorCode::Unavailable)
    }
}

#[cfg_attr(feature = "openapi", utoipa::path(get, path = DESTINATION, responses(
    (status = 200, description = "Current drive destination and edit revision", body = DestinationState),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(in crate::http) async fn read_destination(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
) -> Response {
    #[cfg(unix)]
    return execute(id, move || source.destination(None)).await;
    #[cfg(not(unix))]
    unsupported(id, source)
}

#[cfg_attr(feature = "openapi", utoipa::path(patch, path = DESTINATION, request_body = DestinationPatch, responses(
    (status = 200, description = "Destination after read-back, not route confirmation", body = DestinationState),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(in crate::http) async fn save_destination(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
    patch: Result<Json<DestinationPatch>, JsonRejection>,
) -> Response {
    let patch = match patch {
        Ok(Json(patch)) => patch,
        Err(error) => return super::super::invalid_json(id, error),
    };
    #[cfg(unix)]
    return execute(id, move || source.destination(Some(patch))).await;
    #[cfg(not(unix))]
    unsupported(id, (source, patch))
}

#[cfg_attr(feature = "openapi", utoipa::path(post, path = DESTINATION_SEARCH, request_body = DestinationSearch, responses(
    (status = 200, description = "Geocoding status and up to five matching places", body = DestinationResults),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(in crate::http) async fn search_destination(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
    input: Result<Json<DestinationSearch>, JsonRejection>,
) -> Response {
    let input = match input {
        Ok(Json(input)) => input,
        Err(error) => return super::super::invalid_json(id, error),
    };
    #[cfg(unix)]
    return execute(id, move || source.search(input)).await;
    #[cfg(not(unix))]
    unsupported(id, (source, input))
}

#[cfg_attr(feature = "openapi", utoipa::path(get, path = NAVIGATION_PREVIEW, responses(
    (status = 200, description = "Fresh navigation preview", body = inline(Png), content_type = "image/png",
        headers(("X-Nav-Map-Status" = String, description = "ready"))),
    (status = 204, description = "No usable frame",
        headers(("X-Nav-Map-Status" = String, description = "offroad, waiting, stale, route, position, instruction, tiles or slow"))),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(in crate::http) async fn navigation_preview(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
) -> Response {
    #[cfg(unix)]
    {
        let frame = tokio::task::spawn_blocking(move || source.preview())
            .await
            .unwrap_or(Err(ErrorCode::Unavailable));
        let (status, mut response) = match frame {
            Ok(Preview::Ready(image)) => ("ready", Png(image).into_response()),
            Ok(Preview::Pending(reason)) => (reason, StatusCode::NO_CONTENT.into_response()),
            Err(error) => return request_error(id, error),
        };
        response.headers_mut().insert(
            "x-nav-map-status",
            axum::http::HeaderValue::from_static(status),
        );
        response
    }
    #[cfg(not(unix))]
    unsupported(id, source)
}
