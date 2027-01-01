use super::parameters::{Write, Writes};
use crate::{
    owner::{
        packet::{LegacyFrame, Status},
        Owner,
    },
    sources::Source,
    Error,
};
use openpilot_params::Params;

pub fn status(
    owner: &mut Owner,
    status: Status,
    session: &str,
    now: f64,
    params: &Params,
) -> Result<(), Error> {
    if let Some(index) = status.index {
        owner.serv.command.index = if index == 0 {
            owner.serv.command.index + 1
        } else {
            index
        };
    }
    if std::path::Path::new("/TICI").is_file() {
        let periodic = owner.serv.command.index % 60 == 0;
        if let Some(zone) = status.timezone {
            if periodic || owner.serv.command.timezone.as_deref() != Some(zone.as_str()) {
                super::time_set::set_timezone(&zone, params)?;
                owner.serv.command.timezone = Some(zone);
            }
        }
        if let (true, Some(epoch)) = (periodic, status.epoch) {
            super::time_set::set_time(epoch.map_err(Error::Contract)?)?;
        }
    }
    if let Some((command, argument, command_text, argument_text, command_hashable)) = status.command
    {
        owner.serv.command.command_index = owner.serv.command.index;
        owner.serv.command.command = command;
        owner.serv.command.argument = argument;
        owner.serv.command.command_text = command_text;
        owner.serv.command.argument_text = argument_text;
        owner.serv.command.command_hashable = command_hashable;
    }
    if let Some(fields) = status.control {
        owner.navigation.accept_legacy(fields, session, now);
    }
    if let Some(phone) = status.phone {
        use crate::serv::gps_sources::{Fix, Source};
        owner.serv.gps.phone_angle = phone.heading.map_err(Error::Contract)?.unwrap_or(f64::NAN);
        owner.serv.gps.phone_latitude =
            phone.latitude.map_err(Error::Contract)?.unwrap_or(f64::NAN);
        owner.serv.gps.phone_longitude = phone
            .longitude
            .map_err(Error::Contract)?
            .unwrap_or(f64::NAN);
        owner.serv.gps.phone_accuracy = phone.accuracy.map_err(Error::Contract)?;
        if owner.serv.gps.phone_accuracy.is_finite()
            && (0. ..=30.).contains(&owner.serv.gps.phone_accuracy)
        {
            owner.serv.gps.last_phone = now;
            owner.serv.gps.sources.put(
                Source::Phone,
                Fix {
                    latitude: owner.serv.gps.phone_latitude,
                    longitude: owner.serv.gps.phone_longitude,
                    heading: Some(owner.serv.gps.phone_angle),
                    speed: phone.speed.map_err(Error::Contract)? / 3.6,
                    stamp: now,
                },
            );
        } else {
            owner.serv.gps.sources.remove(Source::Phone);
        }
    }
    Ok(())
}

pub fn frame(
    owner: &mut Owner,
    frame: LegacyFrame,
    session: &str,
    now: f64,
    params: &Params,
    writes: &Writes,
) -> Result<(), Error> {
    owner.events.record(frame.record);
    if let Some(status_value) = frame.status {
        if !owner.stale_rgdata(frame.timestamp, session) {
            match status_value {
                Ok(value) => {
                    if let Err(error) = status(owner, value, session, now, params) {
                        eprintln!("carrot_man legacy status: {error}");
                    }
                }
                Err(error) => {
                    eprintln!("carrot_man legacy status: {error}");
                }
            }
        }
    }
    for auxiliary in frame.auxiliary {
        if let Some(route) = &auxiliary.route {
            // carrot_man handle_route: the legacy route RouteSource keeps.
            owner.route.source.legacy = crate::route_source::coordinates(route.iter().copied());
        }
        owner.navigation.accept_legacy_aux(session, now, auxiliary);
    }
    if let Some(image) = frame.image {
        let selected = owner
            .navigation
            .store
            .select(now)
            .map_err(Error::Contract)?
            .snapshot;
        if selected.is_some_and(|s| s.source == Source::TmapLegacy && s.session_id == session) {
            owner.events.crossroad_summary = Some(image.summary);
            writes.send(Write::Image(image.parameter))?;
        }
    }
    if let Some(debug) = frame.debug {
        writes.send(Write::Debug(debug))?;
    }
    Ok(())
}

/// carrot_man `carrot_route` (7709): a whole legacy route is the one
/// RouteSource keeps. carrot_man stores no NavDestination for it, so a
/// destination saved for Mapbox stays.
pub fn binary_route(owner: &mut Owner, points: &[(f64, f64)], complete: bool) {
    if complete {
        owner.route.source.legacy =
            crate::route_source::coordinates(points.iter().map(|p| (p.1, p.0)));
    }
}
