//! carrot-wip bb2e1232b `test_automatic_request_through_cruise_helper`.
use super::pedals::tests::cruise;
use openpilot_cereal::{
    car_capnp::car_state::{self, button_event, GearShifter},
    log_capnp::{event, longitudinal_plan::LongitudinalPlanSource},
};
use openpilot_messaging::state::State;
use openpilot_params::Params;

fn packet(logged: f64, fill: impl FnOnce(event::Builder<'_>)) -> Vec<u8> {
    let mut message = capnp::message::Builder::new_default();
    let mut event = message.init_root::<event::Builder<'_>>();
    event.set_valid(true);
    event.set_log_mono_time((logged * 1e9) as u64);
    fill(event);
    capnp::serialize::write_message_to_words(&message)
}

fn packets(now: f64, lateral: bool, distance: f32, stale_control: bool) -> [Vec<u8>; 3] {
    let logged = now - 0.001;
    [
        packet(logged, |event| {
            let mut lead = event.init_radar_state().init_lead_one();
            lead.set_status(true);
            lead.set_radar(true);
            lead.set_radar_track_id(38);
            lead.set_model_prob(0.99);
            lead.set_d_rel(distance);
            lead.set_v_rel(-1.);
            lead.set_v_lead(0.9);
            lead.set_a_lead_k(-0.58);
        }),
        packet(logged, |event| {
            event
                .init_longitudinal_plan()
                .set_longitudinal_plan_source(LongitudinalPlanSource::Lead0);
        }),
        packet(if stale_control { 1e-9 } else { logged }, |event| {
            event.init_car_control().set_lat_active(lateral);
        }),
    ]
}

#[test]
fn a_stable_closing_lead_requests_cruise_only_when_nothing_blocks_it() {
    let blocks = [
        "none", "timer", "disabled", "cancel", "latOff", "button", "gas", "hold", "noDist", "stale",
    ];
    for metric in [true, false] {
        for block in blocks {
            let root = tempfile::tempdir().unwrap();
            let params = Params::open(root.path(), "d").unwrap();
            let distance = if block == "noDist" { "0" } else { "400" };
            let mode = if block == "disabled" { "0" } else { "1" };
            for (key, value) in [
                ("AutoCruiseControl", mode),
                ("CruiseOnDist", distance),
                ("CruiseSpeedUnit", "10"),
                ("CruiseSpeedUnitBasic", "1"),
                ("CruiseButtonLongDelay", "40"),
            ] {
                params.put(key, value.as_bytes()).unwrap();
            }
            let mut c = cruise();
            c.params = params;
            // Both pedals were released a while ago: no pedal edge requests.
            c.s._gas_pressed_count = -100;
            c.s._brake_pressed_count = -100;
            c.s._cancel_timer = if block == "timer" { 80 } else { 0 };
            c.s._cruise_cancel_state = block == "cancel";
            let mut message = capnp::message::Builder::new_default();
            let mut cs = message.init_root::<car_state::Builder<'_>>();
            cs.set_can_valid(true);
            cs.set_v_ego(1.9);
            cs.set_v_ego_cluster(1.9);
            cs.set_a_ego(0.15);
            cs.set_gear_shifter(GearShifter::Drive);
            cs.reborrow().init_cruise_state().set_available(true);
            cs.set_gas_pressed(block == "gas");
            cs.set_brake_hold_active(block == "hold");
            if block == "button" {
                let mut button = cs.reborrow().init_button_events(1).get(0);
                button.set_type(button_event::Type::Cancel);
                button.set_pressed(true);
            }
            let mut sm = State::new(&crate::core::SERVICES, Default::default()).unwrap();
            let mut step = |now: f64, distance: f32| {
                let input = packets(now, block != "latOff", distance, block == "stale");
                sm.update(now, &input).unwrap();
                c.update_at(cs.reborrow_as_reader(), &sm, metric, now)
                    .unwrap();
                (c.s._activate_cruise > 0, c.s.log.clone())
            };
            for i in 0..15 {
                let (request, _) = step(1. + f64::from(i) * 0.01, 6.05);
                assert_eq!(request, i >= 9 && block == "none", "{block} {metric} {i}");
            }
            if block == "none" {
                assert_eq!(step(1.15, 6.05).1, "Cruise on (lead preview)");
                assert_eq!(step(1.16, 5.).1, "Cruise on (fcw)");
            }
        }
    }
}
