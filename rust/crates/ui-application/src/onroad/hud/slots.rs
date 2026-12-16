use super::presentation::{self, ColorMode, Override, SetSpeed};
use crate::{paint::color, state::messages, Error};
use openpilot_cereal::custom_capnp::carrot_man;
use openpilot_messaging::state::State;
use openpilot_ui_framework::{draw::Draw, text::Font, text_layout};

pub(crate) const LAVENDER: u32 = color(199, 125, 255, 230);

// Keep three-digit speeds and longer reason strings inside the same fixed cells.
pub(crate) fn fit(draw: &dyn Draw, value: &str, size: f64, width: f64, height: f64) -> f64 {
    let bounds = text_layout::measure(draw, Font::Display, value, size, 0.0);
    size * (width / f64::from(bounds.x).max(1.))
        .min(height / f64::from(bounds.y).max(1.))
        .min(1.)
}

pub(crate) struct Slot {
    pub value: String,
    pub label: String,
    pub color_mode: u8,
}

pub(crate) struct Slots {
    pub reason: Option<Slot>,
    pub curve: Option<Slot>,
    pub junction: String,
}

impl Slots {
    pub(crate) fn from_messages(
        state: &State,
        man: carrot_man::Reader<'_>,
        set_speed_kph: f64,
        scale: f64,
        now: f64,
        debug_speed: bool,
    ) -> Result<Self, Error> {
        // carrotMan is declared on demand, so alive alone never expires a sample.
        let man_fresh = state.topic("carrotMan")?.fresh(now, 1.0);
        // Match navd's external guidance ownership. A peer address alone is not a route.
        let external = man.get_external_route_active();
        let stock_current = if man_fresh && !external && state.topic("carState")?.fresh(now, 0.1) {
            let car = messages::car_state(state)?;
            car.get_can_valid() && !car.get_can_timeout()
        } else {
            false
        };
        let raw_source = man.get_desired_source()?.to_str()?;
        let (source, stock_reason) = match raw_source {
            "hda_curve" | "curve:v" => ("hda_curve", true),
            "hda_ramp" | "ramp:v" | "stock_ramp" => ("hda_ramp", true),
            "stock_turn" => ("turn:v", true),
            _ => (raw_source, false),
        };
        let junction_speed = f64::from(man.get_stock_junction_target_speed());
        let desired_speed = if matches!(raw_source, "stock_turn" | "stock_ramp")
            && 0.0 < junction_speed
            && junction_speed <= 145.0
        {
            junction_speed
        } else {
            f64::from(man.get_desired_speed())
        };
        let plan = state.topic("longitudinalPlan")?;
        let cruise_target = if plan.seen && plan.alive && plan.valid {
            Some(f64::from(
                messages::longitudinal_plan(state)?.get_cruise_target(),
            ))
        } else {
            None
        };
        let mut active = SetSpeed {
            cruise_target,
            desired_speed: (man_fresh && (!stock_reason || stock_current)).then_some(desired_speed),
            source,
            provider: if stock_reason || matches!(source, "curve" | "ramp" | "vturn") {
                ""
            } else {
                man.get_decel_provider()?.to_str()?
            },
            set_speed_kph,
            max_label: "",
            vehicle_navi_active: stock_current && man.get_vehicle_navi_available(),
        }
        .compute();
        if raw_source == "stock_turn" && active.label == "turn" {
            active.speed_color_mode = ColorMode::Vehicle.code();
        }
        let preview = if stock_current {
            navi_curve(
                man.get_vehicle_navi_curve_current_speed(),
                man.get_vehicle_navi_curve_is_ramp(),
                scale,
            )
        } else {
            None
        };
        let junction = if stock_current {
            junction(
                man.get_vehicle_navi_junction_type(),
                man.get_vehicle_navi_junction_side(),
                man.get_vehicle_navi_junction_distance(),
            )
        } else {
            String::new()
        };
        let (reason, curve) = arrange(active, preview, scale, debug_speed);
        Ok(Self {
            reason,
            curve,
            junction,
        })
    }
}

fn arrange(
    active: Override,
    preview: Option<Slot>,
    scale: f64,
    debug_speed: bool,
) -> (Option<Slot>, Option<Slot>) {
    if !active.active {
        return (None, preview);
    }
    let slot = if debug_speed {
        Slot {
            value: "111".into(),
            label: "vturn".into(),
            color_mode: ColorMode::Apply.code(),
        }
    } else {
        Slot {
            value: format!("{:.0}", active.speed_kph * scale),
            label: active.label,
            color_mode: active.speed_color_mode,
        }
    };
    if matches!(slot.label.as_str(), "curve" | "ramp" | "vturn") {
        (None, Some(slot))
    } else {
        (Some(slot), preview)
    }
}

fn navi_curve(speed_kph: f32, ramp: bool, scale: f64) -> Option<Slot> {
    let speed = f64::from(speed_kph);
    (0.0 < speed && speed < 250.0).then(|| Slot {
        value: format!("{:.0}", speed * scale),
        label: if ramp { "ramp" } else { "curve" }.into(),
        color_mode: ColorMode::Vehicle.code(),
    })
}

fn junction(kind: u8, side: u8, distance: i32) -> String {
    // card uses this tuple for its coarse freeway hint without a decoded junction.
    if (kind, side, distance) == (1, 0, 500) || side > 2 || !(0..=600).contains(&distance) {
        return String::new();
    }
    presentation::vehicle_navi_junction(u64::from(kind), u64::from(side), f64::from(distance))
}

#[cfg(test)]
mod tests {
    use super::*;
    use openpilot_cereal::log_capnp::event;

    const NOW: f64 = 10.0;

    fn state(
        configure_man: impl FnOnce(carrot_man::Builder<'_>),
        configure_car: impl FnOnce(openpilot_cereal::car_capnp::car_state::Builder<'_>),
    ) -> Result<State, Error> {
        let mut man = capnp::message::Builder::new_default();
        let mut event = man.init_root::<event::Builder>();
        event.set_valid(true);
        let mut reader = event.init_carrot_man();
        reader.set_vehicle_navi_curve_current_speed(62.4);
        reader.set_vehicle_navi_curve_is_ramp(true);
        reader.set_vehicle_navi_junction_type(1);
        reader.set_vehicle_navi_junction_side(1);
        reader.set_vehicle_navi_junction_distance(300);
        configure_man(reader);

        let mut car = capnp::message::Builder::new_default();
        let mut event = car.init_root::<event::Builder>();
        event.set_valid(true);
        let mut reader = event.init_car_state();
        reader.set_can_valid(true);
        configure_car(reader);

        let mut state = State::new(
            &["carrotMan", "carState", "longitudinalPlan"],
            Default::default(),
        )?;
        state.update(
            NOW,
            &[
                capnp::serialize::write_message_to_words(&man),
                capnp::serialize::write_message_to_words(&car),
            ],
        )?;
        Ok(state)
    }

    fn slots(state: &State, now: f64) -> Result<Slots, Error> {
        Slots::from_messages(state, messages::carrot_man(state)?, 100.0, 1.0, now, false)
    }

    #[test]
    fn active_curves_use_the_same_slot_as_the_stock_preview() -> Result<(), Error> {
        for (source, label, value, mode) in [
            ("hda_curve", "curve", "54", 3),
            ("hda_ramp", "ramp", "54", 3),
            ("stock_ramp", "ramp", "55", 3),
            ("vturn", "vturn", "54", 2),
        ] {
            let state = state(
                |mut man| {
                    man.set_desired_source(source);
                    man.set_desired_speed(54);
                    if source == "stock_ramp" {
                        man.set_stock_junction_target_speed(54.8);
                    }
                },
                |_| {},
            )?;
            let slots = slots(&state, NOW)?;
            assert!(slots.reason.is_none());
            let slot = slots.curve.unwrap();
            assert_eq!(
                (slot.label.as_str(), slot.value.as_str(), slot.color_mode),
                (label, value, mode)
            );
        }

        let state = state(
            |mut man| {
                man.set_desired_source("stock_turn");
                man.set_desired_speed(35);
            },
            |_| {},
        )?;
        let slots = slots(&state, NOW)?;
        let reason = slots.reason.unwrap();
        assert_eq!(
            (reason.label.as_str(), reason.color_mode),
            ("turn", ColorMode::Vehicle.code())
        );
        let preview = slots.curve.unwrap();
        assert_eq!(
            (preview.label.as_str(), preview.value.as_str()),
            ("ramp", "62")
        );
        assert_eq!(slots.junction, "<- FORK 300m");
        Ok(())
    }

    #[test]
    fn stock_hints_require_current_can_and_yield_to_external_guidance() -> Result<(), Error> {
        let speed_only = state(
            |mut man| {
                man.set_active_carrot(2);
                man.set_navi_owner("carrot_navi_v2");
                man.set_desired_speed(47);
                man.set_desired_source("stock_turn");
            },
            |_| {},
        )?;
        let active = slots(&speed_only, NOW)?;
        assert_eq!(active.junction, "<- FORK 300m");
        assert_eq!(active.reason.unwrap().label, "turn");
        let external = state(
            |mut man| {
                man.set_external_route_active(true);
                man.set_desired_speed(60);
                man.set_desired_source("cam");
                man.set_decel_provider("naver_v1");
            },
            |_| {},
        )?;
        let panel = slots(&external, NOW)?;
        assert!(panel.curve.is_none());
        assert!(panel.junction.is_empty());
        assert_eq!(panel.reason.unwrap().label, "N cam");

        let invalid = state(|_| {}, |mut car| car.set_can_timeout(true))?;
        let panel = slots(&invalid, NOW)?;
        assert!(panel.curve.is_none() && panel.junction.is_empty());

        let fresh = state(
            |mut man| {
                man.set_active_carrot(6);
                man.set_desired_source("vturn");
                man.set_desired_speed(54);
            },
            |_| {},
        )?;
        let panel = slots(&fresh, NOW)?;
        assert_eq!(panel.junction, "<- FORK 300m");
        assert_eq!(panel.curve.unwrap().label, "vturn");
        let panel = slots(&fresh, NOW + 1.01)?;
        assert!(panel.curve.is_none() && panel.junction.is_empty());
        Ok(())
    }

    #[test]
    fn junction_and_preview_value_boundaries() {
        assert_eq!(junction(2, 2, 0), "MERGE -> NOW");
        assert_eq!(junction(2, 0, 120), "MERGE 120m");
        assert!(junction(1, 0, 500).is_empty());
        assert!(junction(0, 1, 50).is_empty());
        assert!(junction(2, 3, 0).is_empty());
        assert!(junction(2, 2, -1).is_empty());
        assert!(junction(2, 2, 601).is_empty());
        for invalid in [0.0, 250.0, f32::NAN] {
            assert!(navi_curve(invalid, false, 1.0).is_none());
        }
        let mph = navi_curve(100.0, false, 0.621371).unwrap();
        assert_eq!((mph.label.as_str(), mph.value.as_str()), ("curve", "62"));
    }
}
