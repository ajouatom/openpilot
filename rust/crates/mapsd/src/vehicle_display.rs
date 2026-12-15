//! The car's checked 0x374 feed can locate the web map even before it
//! supplies a course. Nothing in this module feeds navd or the model.
use super::{
    car_state, display, display_target_from_car, Motion, NavigationPosition, Position, Target,
};
use car_state::GearShifter::{Drive, Park};
use openpilot_mapsd::renderer::LocationMarker;
use openpilot_navd::position::MAX_LATITUDE;

const FIX_AGE: f64 = 2.;
// Count from the original CAN observation, never the last screen refresh.
const BACKGROUND_AGE: f64 = 2.5;

#[derive(Default)]
pub(super) struct VehicleDisplay {
    scale: display::ViewScale,
    last: Option<(u64, f64, Position, f64)>,
}

fn vehicle_fix(car: car_state::Reader<'_>, now: f64) -> Option<NavigationPosition> {
    let gps = car.get_vehicle_gps().ok()?;
    let stamp = gps.get_sample_mono_time() as f64 / 1e9;
    let latitude = gps.get_latitude();
    let longitude = gps.get_longitude();
    if !gps.get_available()
        || !gps.get_valid()
        || stamp <= 0.
        || !(0. ..FIX_AGE).contains(&(now - stamp))
        || !(latitude > 0. && latitude <= MAX_LATITUDE && longitude > 0. && longitude <= 180.)
    {
        return None;
    }
    let heading = f64::from(gps.get_heading_deg());
    Some(NavigationPosition {
        latitude,
        longitude,
        bearing: if gps.get_heading_valid() && (0. ..360.).contains(&heading) {
            heading
        } else {
            f64::NAN
        },
        speed: f64::from(car.get_v_ego()).abs(),
        time: stamp,
        fix_time: stamp,
    })
}

impl VehicleDisplay {
    pub(super) fn target(
        &mut self,
        car: car_state::Reader<'_>,
        fresh: bool,
        now: f64,
        fused: Option<&NavigationPosition>,
        from_vehicle: bool,
    ) -> Target {
        let nav = car.get_vehicle_navi_display_route();
        let status = nav.get_display_status();
        let epoch = nav.get_display_start_mono_time();
        let gear = car.get_gear_shifter();
        let speed = f64::from(car.get_v_ego());
        // P can report a small residual wheel speed while standstill is
        // asserted. This is a live point only, never a retained park anchor.
        let parked = gear == Ok(Park) && car.get_standstill() && speed.abs() < 0.5;
        let previous = self.last.take();
        if !parked && gear != Ok(Drive) {
            return Target::Off;
        }
        if !fresh
            || !car.get_can_valid()
            || !(0. ..=90.).contains(&speed.abs())
            || status == 3
            || (!parked && !matches!(status, 1 | 2 | 4))
        {
            return display_target_from_car(car, false, now, None, &mut self.scale);
        }
        let vehicle = vehicle_fix(car, now);
        // Keep an already fused, moving fix. A stale carrotMan copy must
        // not bring a vehicle sample rejected by card back to life.
        let fused = fused.filter(|f| {
            (!from_vehicle || vehicle.is_some_and(|v| (v.fix_time - f.fix_time).abs() < 1e-6))
                && (0. ..FIX_AGE).contains(&(now - f.fix_time))
                && f.latitude.abs() <= MAX_LATITUDE
                && f.longitude.abs() <= 180.
                && (f.latitude != 0. || f.longitude != 0.)
                && (0. ..=90.).contains(&f.speed)
        });
        let active = !parked && status == 2 && epoch != 0;
        let expired = !parked && status == 1 && epoch != 0 && nav.get_display_continuity_lost();
        let route_idle = !parked && status == 1 && fused.is_some();
        if !active && !route_idle && !expired && vehicle.is_none() {
            return display_target_from_car(car, fresh, now, fused, &mut self.scale);
        }
        let headed = fused.filter(|f| (active || expired) && f.bearing.is_finite());
        let fix = headed.or(vehicle.as_ref()).or(fused);
        let Some(fix) = fix else {
            if let Some((old, stamp, pose, view)) = previous.filter(|(old, stamp, ..)| {
                active && *old == epoch && (0. ..BACKGROUND_AGE).contains(&(now - stamp))
            }) {
                self.last = Some((old, stamp, pose, view));
                return Target::Area {
                    epoch,
                    pose,
                    view,
                    marker: LocationMarker::Last,
                };
            }
            return Target::Status {
                epoch,
                reason: "position",
            };
        };
        if active && fix.bearing.is_finite() {
            let target = display_target_from_car(car, fresh, now, Some(fix), &mut self.scale);
            if let Target::Active { motion, view, .. } = target {
                if from_vehicle || headed.is_none() {
                    self.last = Some((epoch, fix.fix_time, motion.pose, view));
                }
            }
            return target;
        }
        if expired
            && !car.get_standstill()
            && speed >= super::MIN_SPEED
            && fix.speed >= super::MIN_SPEED
            && fix.bearing.is_finite()
        {
            return Target::Active {
                epoch,
                motion: Motion {
                    pose: Position {
                        longitude: fix.longitude,
                        latitude: fix.latitude,
                        bearing: fix.bearing,
                    },
                    speed: fix.speed,
                },
                turn: None,
                merge: None,
                view: self.scale.update(now, speed, None),
                horizon: 0.,
                continuity_lost: true,
                selection_expired: true,
            };
        }
        // A north-up locator has no direction or inferred route, including
        // when the car has a position but guidance has not started yet.
        Target::Area {
            epoch: if parked { 0 } else { epoch },
            pose: Position {
                longitude: fix.longitude,
                latitude: fix.latitude,
                bearing: 0.,
            },
            view: self.scale.update(now, speed.abs(), None),
            marker: LocationMarker::Dot,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use capnp::message::{Builder, HeapAllocator};

    fn sample() -> Builder<HeapAllocator> {
        let mut message = Builder::new_default();
        let mut car = message.init_root::<car_state::Builder>();
        car.set_gear_shifter(Drive);
        car.set_v_ego(20.);
        car.set_can_valid(true);
        let mut nav = car.reborrow().init_vehicle_navi_display_route();
        nav.set_display_status(2);
        nav.set_display_start_mono_time(1);
        let mut gps = car.init_vehicle_gps();
        gps.set_available(true);
        gps.set_valid(true);
        gps.set_sample_mono_time(10_000_000_000);
        gps.set_latitude(37.);
        gps.set_longitude(127.);
        gps.set_heading_valid(true);
        gps.set_heading_deg(90.);
        message
    }

    #[test]
    fn cold_park_and_unheaded_departure_show_a_north_up_dot() {
        let mut m = sample();
        let mut car = m.get_root::<car_state::Builder>().unwrap();
        car.set_gear_shifter(Park);
        car.set_standstill(true);
        car.set_v_ego(0.);
        car.reborrow()
            .get_vehicle_gps()
            .unwrap()
            .set_heading_valid(false);
        let mut display = VehicleDisplay::default();
        for status in [1, 2, 4] {
            car.reborrow()
                .get_vehicle_navi_display_route()
                .set_display_status(status);
            assert!(
                matches!(display.target(car.reborrow_as_reader(), true, 10.1, None, false),
                Target::Area { marker: LocationMarker::Dot, pose, .. }
                if pose.bearing == 0. && pose.latitude == 37. && pose.longitude == 127.)
            );
        }
        car.set_gear_shifter(Drive);
        car.set_standstill(false);
        car.set_v_ego(1.);
        car.reborrow()
            .get_vehicle_navi_display_route()
            .set_display_status(2);
        assert!(matches!(
            display.target(car.reborrow_as_reader(), true, 10.2, None, false),
            Target::Area {
                marker: LocationMarker::Dot,
                ..
            }
        ));
        car.set_gear_shifter(car_state::GearShifter::Reverse);
        assert!(matches!(
            display.target(car.into_reader(), true, 10.3, None, false),
            Target::Off
        ));
    }

    #[test]
    fn park_speed_noise_cannot_turn_a_live_point_into_an_anchor() {
        let mut m = sample();
        let mut car = m.get_root::<car_state::Builder>().unwrap();
        car.set_gear_shifter(Park);
        car.set_standstill(true);
        car.set_v_ego(0.13);
        let mut display = VehicleDisplay::default();
        assert!(matches!(
            display.target(car.reborrow_as_reader(), true, 10.1, None, false),
            Target::Area {
                marker: LocationMarker::Dot,
                ..
            }
        ));
        car.set_standstill(false);
        assert!(matches!(
            display.target(car.reborrow_as_reader(), true, 10.2, None, false),
            Target::Off
        ));
        car.set_standstill(true);
        car.set_v_ego(0.5);
        assert!(matches!(
            display.target(car.reborrow_as_reader(), true, 10.3, None, false),
            Target::Off
        ));
        car.set_v_ego(0.);
        assert!(matches!(
            display.target(car.into_reader(), true, 12., None, false),
            Target::Off
        ));
    }

    #[test]
    fn tunnel_fallback_and_recovery_do_not_project_a_second_time() {
        let m = sample();
        let car = m.get_root_as_reader::<car_state::Reader>().unwrap();
        let mut display = VehicleDisplay::default();
        let fused = NavigationPosition {
            latitude: 37.001,
            longitude: 127.001,
            bearing: 93.,
            time: 10.2,
            fix_time: 10.,
            speed: 20.,
        };
        for (input, vehicle_source, expected) in [
            (Some(&fused), false, 93.),
            (None, false, 90.),
            (Some(&fused), true, 93.),
            (Some(&fused), false, 93.),
        ] {
            let target = display.target(car, true, 10.2, input, vehicle_source);
            assert!(matches!(target, Target::Active { motion, .. }
                if motion.pose.bearing == expected
                && motion.pose.latitude == input.map_or(37., |f| f.latitude)));
        }
    }

    #[test]
    fn expired_selection_uses_fresh_position_without_reusing_the_turn_or_heading() {
        let mut message = sample();
        let mut car = message.get_root::<car_state::Builder>().unwrap();
        car.reborrow().get_vehicle_gps().unwrap().set_valid(false);
        let mut nav = car.reborrow().get_vehicle_navi_display_route();
        nav.set_display_status(1);
        nav.set_display_continuity_lost(true);
        nav.set_display_turn_side(2);
        nav.set_display_turn_distance(300.);
        let fused = NavigationPosition {
            latitude: 37.,
            longitude: 127.,
            bearing: 93.,
            time: 10.,
            fix_time: 10.,
            speed: 20.,
        };
        let mut display = VehicleDisplay::default();
        let target = display.target(car.reborrow_as_reader(), true, 10.1, Some(&fused), false);
        assert!(matches!(
            target,
            Target::Active {
                epoch: 1,
                selection_expired: true,
                turn: None,
                merge: None,
                ..
            }
        ));
        let mut nav = car.reborrow().get_vehicle_navi_display_route();
        nav.set_display_start_mono_time(0);
        nav.set_display_continuity_lost(false);
        assert!(matches!(
            display.target(car.reborrow_as_reader(), true, 10.2, Some(&fused), false),
            Target::Area { marker: LocationMarker::Dot, pose, .. } if pose.bearing == 0.
        ));
        assert!(matches!(
            display.target(car.into_reader(), true, 12., Some(&fused), false),
            Target::Status {
                reason: "route",
                ..
            }
        ));
    }

    #[test]
    fn frozen_vehicle_rejects_its_echo_and_expires_from_original_observation() {
        let mut m = sample();
        let mut car = m.get_root::<car_state::Builder>().unwrap();
        let mut display = VehicleDisplay::default();
        let cached = vehicle_fix(car.reborrow_as_reader(), 10.1).unwrap();
        assert!(matches!(
            display.target(car.reborrow_as_reader(), true, 10.1, None, false),
            Target::Active { .. }
        ));
        car.reborrow().get_vehicle_gps().unwrap().set_valid(false);
        for now in [11., 11.9, 12.499] {
            assert!(matches!(
                display.target(car.reborrow_as_reader(), true, now, Some(&cached), true),
                Target::Area {
                    marker: LocationMarker::Last,
                    ..
                }
            ));
        }
        assert!(matches!(
            display.target(car.reborrow_as_reader(), true, 12.5, None, false),
            Target::Status {
                reason: "position",
                ..
            }
        ));
        let mut gps = car.reborrow().get_vehicle_gps().unwrap();
        gps.set_valid(true);
        gps.set_sample_mono_time(13_000_000_000);
        assert!(matches!(
            display.target(car.into_reader(), true, 13.1, None, false),
            Target::Active { .. }
        ));
    }

    #[test]
    fn no_background_across_epochs_invalid_can_or_stale_topics() {
        for (epoch, can_valid, fresh, status) in [
            (2, true, true, 2),
            (1, false, true, 2),
            (1, true, false, 2),
            (1, true, true, 3),
        ] {
            let mut m = sample();
            let mut car = m.get_root::<car_state::Builder>().unwrap();
            let mut display = VehicleDisplay::default();
            display.target(car.reborrow_as_reader(), true, 10.1, None, false);
            car.set_can_valid(can_valid);
            let mut nav = car.reborrow().get_vehicle_navi_display_route();
            nav.set_display_start_mono_time(epoch);
            nav.set_display_status(status);
            if epoch == 2 {
                car.reborrow().get_vehicle_gps().unwrap().set_valid(false);
            }
            assert!(matches!(
                display.target(car.into_reader(), fresh, 11., None, false),
                Target::Status { .. }
            ));
        }
    }

    #[test]
    fn timestamps_bounds_and_direction_are_checked_separately() {
        let mut m = sample();
        let mut car = m.get_root::<car_state::Builder>().unwrap();
        for now in [9.9, 12., 99.] {
            assert!(vehicle_fix(car.reborrow_as_reader(), now).is_none());
        }
        for latitude in [f64::NAN, 0., 86.] {
            car.reborrow()
                .get_vehicle_gps()
                .unwrap()
                .set_latitude(latitude);
            assert!(vehicle_fix(car.reborrow_as_reader(), 10.).is_none());
        }
        let mut gps = car.reborrow().get_vehicle_gps().unwrap();
        gps.set_latitude(37.);
        gps.set_heading_deg(f32::NAN);
        assert!(vehicle_fix(car.reborrow_as_reader(), 10.)
            .unwrap()
            .bearing
            .is_nan());
        car.reborrow()
            .get_vehicle_gps()
            .unwrap()
            .set_available(false);
        assert!(vehicle_fix(car.into_reader(), 10.).is_none());
    }
}
