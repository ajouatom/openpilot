//! The `obdData` compact frame (id 22) for the drive HUD tire / battery badge:
//! joongyu01/carrot-wip-dev `realtime/compact_state.py` (`SERVICE_SCHEMAS`),
//! decoded by `web/js/realtime/vision_compact.js`.
use openpilot_cereal::{custom_capnp::obd_data, log_capnp::event};

type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

fn frame(fill: impl FnOnce(obd_data::Builder<'_>)) -> Result<Vec<u8>> {
    let mut message = capnp::message::Builder::new_default();
    fill(message.init_root::<event::Builder<'_>>().init_obd_data());
    let bytes = capnp::serialize::write_message_to_words(&message);
    Ok(openpilot_carrot_state::encode("obdData", &bytes, 0x0102)?)
}

/// CVS1 header: magic, service id 22, a zero byte, the sequence (little endian).
fn header() -> Vec<u8> {
    b"CVS1\x16\x00\x02\x01".to_vec()
}

fn text(out: &mut Vec<u8>, value: &str) {
    out.extend(u16::try_from(value.len()).unwrap_or(0).to_le_bytes());
    out.extend(value.as_bytes());
}

#[test]
fn obd_data_is_a_compact_service() {
    assert!(openpilot_carrot_state::services().any(|name| name == "obdData"));
}

#[test]
fn tires_are_f32_pairs_and_battery_values_python_float_text() -> Result<()> {
    let tires = [(40.6f32, 16.0f32), (40.2, 15.0), (40.6, 17.0), (39.8, 16.0)];
    let got = frame(|mut obd| {
        obd.set_connected(true);
        let mut list = obd.reborrow().init_tires(4);
        for (index, (psi, temperature)) in (0..).zip(tires) {
            let mut tire = list.reborrow().get(index);
            tire.set_pressure_psi(psi);
            tire.set_temperature_c(temperature);
        }
        obd.set_batt_temp_max(10.0);
        obd.set_pack_voltage(742.4);
        obd.set_pack_power(-5.4);
        obd.set_avail_discharge_power(277.0);
        obd.set_avail_charge_power(f32::NAN);
    })?;
    let mut want = header();
    want.extend([1, 4]);
    for (psi, temperature) in tires {
        want.extend(psi.to_le_bytes());
        want.extend(temperature.to_le_bytes());
    }
    // Python str() of each Float32 read back as a double; NaN (not read) stays "nan".
    for value in [
        "10.0",
        "742.4000244140625",
        "-5.400000095367432",
        "277.0",
        "nan",
    ] {
        text(&mut want, value);
    }
    assert_eq!(got, want);
    Ok(())
}

#[test]
fn an_unread_tire_is_zero_and_an_exact_zero_value_is_empty_text() -> Result<()> {
    // compact_state.py: f32 packs NaN as 0, and `str(value or "")` sends an
    // exact 0.0 as "" (the web then shows nothing for it).
    let got = frame(|mut obd| {
        let mut tire = obd.reborrow().init_tires(1).get(0);
        tire.set_pressure_psi(f32::NAN);
        tire.set_temperature_c(f32::NAN);
        obd.set_batt_temp_max(0.0);
        obd.set_pack_voltage(f32::NAN);
        obd.set_pack_power(-0.0);
        obd.set_avail_discharge_power(f32::INFINITY);
        obd.set_avail_charge_power(f32::NEG_INFINITY);
    })?;
    let mut want = header();
    want.extend([0, 1]);
    want.extend([0; 8]);
    for value in ["", "nan", "", "inf", "-inf"] {
        text(&mut want, value);
    }
    assert_eq!(got, want);
    Ok(())
}

#[test]
fn before_the_first_read_the_frame_has_no_tires_and_empty_text() -> Result<()> {
    // A default ObdData (obdd has not filled it): disconnected, no tires, 0.0 everywhere.
    let mut want = header();
    want.extend([0, 0]);
    want.extend([0; 10]);
    assert_eq!(frame(|_| {})?, want);
    Ok(())
}
