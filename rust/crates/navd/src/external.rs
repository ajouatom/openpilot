//! When navd steps aside for an external navigation app.
//!
//! navd.py steps aside whenever `carrotMan.activeCarrot > 0`. carrot_serv
//! uses that one number for two things (its own comment: 1 CarrotMan active,
//! 2 SDI active, 3 speed decel, 4 section, 5 bump, 6 speed limit): 1 and 2
//! mean an app is connected, 3 to 6 only say why carrot is slowing down. Those
//! come from the car's own navigation over CAN too (speed bump 5, section 4,
//! school zone 6, rear camera 3) with no app at all, and then navd.py blanked
//! its own Mapbox guidance and, each time the reason went back to 0, cleared
//! and recomputed the route. On drive 00000ccb that left the last 106 s
//! without a single instruction and missed the turn home.
//!
//! The speed provider can be connected throughout a drive without a route.
use openpilot_cereal::custom_capnp::carrot_navi_state::{self, guidance};
use openpilot_cereal::log_capnp::nav_instruction;

/// Do not feed navd's own remaining distance, mirrored by carrotMan, back
/// into this decision. Only carrot-man knows which app owns a route.
pub fn external_navigation(alive_and_valid: bool, route_active: bool) -> bool {
    alive_and_valid && route_active
}

/// The only valid instruction that can coexist with an OEM junction.
/// Reject unknown fields and partial instructions during a route change.
pub fn speed_limit_only(nav: nav_instruction::Reader<'_>) -> bool {
    let speed = nav.get_speed_limit();
    speed.is_finite()
        && speed > 0.
        && nav.get_speed_limit_sign().is_ok()
        && nav
            .get_maneuver_type()
            .is_ok_and(|kind| kind == "" || kind == "invalid")
        && nav.get_maneuver_modifier().is_ok_and(|text| text == "")
        && nav.get_maneuver_primary_text().is_ok_and(|text| text == "")
        && nav
            .get_maneuver_secondary_text()
            .is_ok_and(|text| text == "")
        && nav.get_maneuver_distance() == 0.
        && nav.get_distance_remaining() == 0.
        && nav.get_time_remaining() == 0.
        && nav.get_time_remaining_typical() == 0.
        && nav.get_all_maneuvers().is_ok_and(|list| list.is_empty())
        && nav.get_lanes().is_ok_and(|list| list.is_empty())
        && !nav.get_show_full()
}

/// A route-less Carrot app sends a present zero TBT (even in guiding mode).
/// Preserve an actual point, direction or instruction at the turn itself.
pub fn empty_tbt(g: guidance::Reader<'_>) -> capnp::Result<bool> {
    let road = g.get_road_name()?;
    Ok((road.is_empty() || road == "\0")
        && g.get_turn_type() == 0
        && g.get_distance_m() == 0
        && g.get_time_sec() == 0
        && !g.get_point_valid()
        && g.get_main_text()?.is_empty()
        && g.get_near_direction()?.is_empty()
        && g.get_mid_direction()?.is_empty()
        && g.get_far_direction()?.is_empty())
}

/// Items can be repeated independently in later speed messages.
#[derive(Clone, Copy, Debug)]
pub struct V2RouteClaims {
    pub current: bool,
    pub next: bool,
    pub route: bool,
    pub status: bool,
}

pub fn v2_route_claims(nav: carrot_navi_state::Reader<'_>) -> capnp::Result<V2RouteClaims> {
    let status = nav.get_navigation_status()?;
    let route = nav.get_route()?;
    let current = nav.get_guidance_current()?;
    let next = nav.get_guidance_next()?;
    let present = current.get_meta()?.get_present();
    let placeholder = present && empty_tbt(current)?;
    let mode = status.get_mode()?;
    Ok(V2RouteClaims {
        current: present && !placeholder,
        next: next.get_meta()?.get_present() && !empty_tbt(next)?,
        route: route.get_meta()?.get_present()
            || !route.get_polyline()?.is_empty()
            || route.get_total_distance_m() > 0
            || route.get_remaining_distance_m() > 0
            || route.get_remaining_time_sec() > 0,
        status: status.get_off_route()
            || status.get_route_present()
            || (status.get_meta()?.get_present()
                && ((mode != "" && mode != "idle" && mode != "guiding")
                    || (!placeholder && (status.get_guidance_active() || mode == "guiding")))),
    })
}

/// Only carrotMan can extend this lease at a standstill using the odometer.
pub fn v2_route_claim(nav: carrot_navi_state::Reader<'_>, now: f64) -> capnp::Result<bool> {
    if !nav.get_connected() {
        return Ok(false);
    }
    let claims = v2_route_claims(nav)?;
    let fresh = |meta: carrot_navi_state::item_meta::Reader<'_>| {
        let receipt = meta.get_received_mono_time_nanos() as f64 / 1e9;
        (0. ..10.).contains(&(now - receipt))
    };
    Ok(
        (claims.current && fresh(nav.get_guidance_current()?.get_meta()?))
            || (claims.next && fresh(nav.get_guidance_next()?.get_meta()?))
            || (claims.route && fresh(nav.get_route()?.get_meta()?))
            || (claims.status && fresh(nav.get_navigation_status()?.get_meta()?)),
    )
}

#[cfg(test)]
mod tests {
    use super::external_navigation;

    #[test]
    fn only_a_live_route_claim_suspends_navd() {
        assert!(external_navigation(true, true));
        assert!(!external_navigation(true, false));
        assert!(!external_navigation(false, true));
    }

    #[test]
    fn raw_claim_expires_by_item_even_when_speed_keeps_updating() -> capnp::Result<()> {
        let mut message = capnp::message::Builder::new_default();
        let mut nav = message.init_root::<super::carrot_navi_state::Builder>();
        nav.set_connected(true);
        let mut turn = nav.reborrow().init_guidance_current();
        turn.set_turn_type(13);
        let mut meta = turn.init_meta();
        meta.set_present(true);
        meta.set_received_mono_time_nanos(5_000_000_000);
        nav.reborrow()
            .init_speed()
            .init_meta()
            .set_received_mono_time_nanos(15_000_000_000);
        assert!(super::v2_route_claim(nav.reborrow_as_reader(), 14.99)?);
        assert!(!super::v2_route_claim(nav.reborrow_as_reader(), 15.)?);
        let mut status = nav.reborrow().init_navigation_status();
        status.set_mode("rerouting");
        let mut meta = status.init_meta();
        meta.set_present(true);
        meta.set_received_mono_time_nanos(15_000_000_000);
        assert!(super::v2_route_claim(nav.reborrow_as_reader(), 15.)?);
        assert!(!super::v2_route_claim(nav.reborrow_as_reader(), 25.)?);
        Ok(())
    }

    #[test]
    fn zero_tbt_does_not_mask_an_actual_route_or_a_reroute() -> capnp::Result<()> {
        let mut message = capnp::message::Builder::new_default();
        let mut nav = message.init_root::<super::carrot_navi_state::Builder>();
        nav.set_connected(true);
        assert!(!super::v2_route_claim(nav.reborrow_as_reader(), 1.)?);
        let mut status = nav.reborrow().init_navigation_status();
        status.reborrow().init_meta().set_present(true);
        status.set_mode("guiding");
        status.set_guidance_active(true);
        assert!(super::v2_route_claim(nav.reborrow_as_reader(), 1.)?);
        let mut current = nav.reborrow().init_guidance_current();
        current.reborrow().init_meta().set_present(true);
        current.set_road_name("\0");
        assert!(!super::v2_route_claim(nav.reborrow_as_reader(), 1.)?);
        nav.reborrow().get_guidance_current()?.set_road_name("Main");
        assert!(super::v2_route_claim(nav.reborrow_as_reader(), 1.)?);
        nav.reborrow().get_guidance_current()?.set_road_name("");
        nav.reborrow().init_route().set_remaining_time_sec(1);
        assert!(super::v2_route_claim(nav.reborrow_as_reader(), 1.)?);
        nav.reborrow().get_route()?.set_remaining_time_sec(0);
        nav.reborrow()
            .get_navigation_status()?
            .set_route_present(true);
        assert!(super::v2_route_claim(nav.reborrow_as_reader(), 1.)?);
        nav.reborrow()
            .get_navigation_status()?
            .set_route_present(false);
        nav.reborrow().get_navigation_status()?.set_off_route(true);
        assert!(super::v2_route_claim(nav.reborrow_as_reader(), 1.)?);
        nav.reborrow().get_navigation_status()?.set_off_route(false);
        nav.reborrow()
            .get_navigation_status()?
            .set_mode("rerouting");
        assert!(super::v2_route_claim(nav.reborrow_as_reader(), 1.)?);
        nav.reborrow().get_navigation_status()?.set_mode("guiding");
        nav.reborrow().get_guidance_current()?.set_point_valid(true);
        assert!(super::v2_route_claim(nav.reborrow_as_reader(), 1.)?);
        nav.reborrow()
            .get_guidance_current()?
            .set_point_valid(false);
        let mut next = nav.reborrow().init_guidance_next();
        next.reborrow().init_meta().set_present(true);
        next.set_turn_type(12);
        assert!(super::v2_route_claim(nav.reborrow_as_reader(), 1.)?);
        Ok(())
    }
}
