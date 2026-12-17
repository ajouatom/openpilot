//! Model route ownership is keyed by the OEM observation, not the fact
//! that both the old and new routes happen to be stock routes.
use super::{car_state, output, Candidate, Turn};
use std::path::Path;

#[derive(Default)]
pub(super) struct Refresh {
    lookup: Option<(Turn, f64)>,
    active: Option<Turn>,
    // Keep the last successful owner through transient rendering failures.
    published: Option<Turn>,
    withdrawn: bool,
}

impl Refresh {
    pub(super) fn reset_match(&mut self) {
        self.lookup = None;
    }

    pub(super) fn lookup_due(&mut self, turn: Turn, now: f64) -> bool {
        if self
            .lookup
            .is_some_and(|(old, next)| old == turn && now < next)
        {
            return false;
        }
        self.lookup = Some((turn, now + 0.5));
        true
    }

    pub(super) fn withdraw(&mut self, offered: Option<Turn>, out: &Path) -> bool {
        if self.published.is_none() || self.published == offered {
            return false;
        }
        self.published = None;
        self.withdrawn = true;
        self.active = None;
        if let Err(error) = output::withdraw(out) {
            eprintln!("mapsd: withdraw stock map: {error}");
        }
        true
    }

    pub(super) fn publish(&mut self, out: &Path, map: &output::Map) -> std::io::Result<()> {
        // A polling reader can miss the initial withdrawal. Keep the marker
        // through tile errors, slow renders and retries until a map is live.
        if self.withdrawn && !map.valid {
            return output::withdraw(out);
        }
        output::write(out, map)?;
        if map.valid {
            self.published = self.active;
            self.withdrawn = false;
        }
        Ok(())
    }

    pub(super) fn update(&mut self, active: Option<Turn>) -> bool {
        let changed = self.active != active;
        self.active = active;
        changed
    }
}

// Diagnostics only. In particular, display selection and preview distance
// must never grant the model a turn or a speed target.
pub(super) fn waiting_reason(
    car: Option<car_state::Reader<'_>>,
    moving: bool,
    now: f64,
) -> &'static str {
    let Some(car) = car else { return "route" };
    let route = car.get_vehicle_navi_display_route();
    match route.get_status() {
        3 => return "stock_recalculating",
        2 => (),
        _ => return "route",
    }
    if let Some(candidate) = Candidate::read(car, (now * 1e9) as u64) {
        let opposite = if candidate.turn.side == 1 {
            car.get_right_blinker()
        } else {
            car.get_left_blinker()
        };
        return if car.get_brake_pressed() || car.get_gas_pressed() {
            "stock_pedal"
        } else if opposite {
            "stock_opposite"
        } else if !moving {
            "stock_position"
        } else if !candidate.turn.city {
            "stock_exit_pending"
        } else {
            "stock_match_pending"
        };
    }
    match route.get_display_status() {
        1 => "stock_wait_selection",
        4 => "stock_position",
        2 if route.get_display_turn_distance()
            > openpilot_navd::stock_turn::MAX_DISTANCE as f32 =>
        {
            "stock_outside_window"
        }
        _ => "stock_wait_turn",
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reroute_replaces_the_model_map_even_when_both_turns_have_the_same_side() {
        let file = std::env::temp_dir().join(format!("mapsd-route-{}.map", std::process::id()));
        let a = Turn {
            epoch: 1,
            stamp: 2,
            city: true,
            side: 1,
        };
        let b = Turn {
            epoch: 3,
            stamp: 4,
            ..a
        };
        let c = Turn {
            stamp: 5,
            side: 2,
            ..b
        };
        let mut refresh = Refresh::default();
        assert!(refresh.lookup_due(a, 10.));
        assert!(refresh.update(Some(a)));
        let mut map = output::Map {
            rendered_ns: 10_000_000_000,
            valid: true,
            route_id: 0,
            image: vec![42; output::MAP_BYTES],
        };
        refresh.publish(&file, &map).unwrap();
        assert!(!refresh.lookup_due(a, 10.1));
        assert!(!refresh.withdraw(Some(a), &file));
        assert!(output::live(&file, 10_100_000_000));
        assert!(refresh.withdraw(Some(b), &file));
        assert!(!output::live(&file, 10_100_000_000));
        assert!(output::read(&file).unwrap().image.iter().all(|&px| px == 0));
        assert!(refresh.lookup_due(b, 10.1));
        assert!(refresh.update(Some(b)));
        // The new route matched immediately, but its tile fetch and then
        // its first render failed before the badge polled the file.
        map.valid = false;
        map.image.fill(0);
        map.rendered_ns += 100_000_000;
        refresh.publish(&file, &map).unwrap();
        map.rendered_ns += 100_000_000;
        refresh.publish(&file, &map).unwrap();
        let withdrawn = output::read(&file).unwrap();
        assert!(!withdrawn.valid);
        assert_eq!((withdrawn.rendered_ns, withdrawn.route_id), (0, 0));
        map.valid = true;
        map.image.fill(42);
        refresh.publish(&file, &map).unwrap();
        assert!(output::live(&file, 10_200_000_000));
        // Ordinary gaps within a single turn retain the existing badge hold.
        map.valid = false;
        map.image.fill(0);
        refresh.publish(&file, &map).unwrap();
        assert_eq!(output::read(&file).unwrap().rendered_ns, map.rendered_ns);
        assert!(refresh.update(None));
        assert!(refresh.withdraw(None, &file));
        assert!(!refresh.withdraw(None, &file));
        assert!(!refresh.lookup_due(b, 10.3));
        assert!(refresh.lookup_due(c, 10.3));
        assert!(!output::live(&file, 10_300_000_000));
        std::fs::remove_file(file).unwrap();
    }

    #[test]
    fn morning_sequence_distinguishes_expiry_from_recalculation_and_no_guidance() {
        let mut msg = capnp::message::Builder::new_default();
        let mut car = msg.init_root::<car_state::Builder>();
        car.set_can_valid(true);
        car.set_gear_shifter(car_state::GearShifter::Drive);
        for (status, display, distance, reason) in [
            (2, 2, 926., "stock_outside_window"),
            (2, 1, 0., "stock_wait_selection"),
            (3, 3, 0., "stock_recalculating"),
            (1, 1, 0., "route"),
            (2, 2, 0., "stock_wait_turn"),
        ] {
            let mut nav = car.reborrow().init_vehicle_navi_display_route();
            nav.set_status(status);
            nav.set_display_status(display);
            nav.set_display_turn_distance(distance);
            assert_eq!(
                waiting_reason(Some(car.reborrow_as_reader()), true, 1.),
                reason
            );
            assert!(Candidate::read(car.reborrow_as_reader(), 1_000_000_000).is_none());
        }
    }
}
