//! Snapshot -> obdData event (obd/obdd.py fill), and which read set a car gets (profile_of).
use crate::obdd::{Profile, Snapshot};
use capnp::{dynamic_value, introspect::TypeVariant, primitive_list};
use openpilot_cereal::{custom_capnp::obd_data, log_capnp::event};

/// opendbc HyundaiFlags.EV
const HYUNDAI_EV: u32 = 1 << 11;

/// CarParams -> EV (the Ioniq 5 PE set) when the Hyundai EV flag is set (also HYUNDAI_NEXO, which carries it),
/// else ICE (Mode 01): HEV, PHEV, NEXO_1ST_GEN (FCEV flag only) and other brands.
pub fn profile_of(brand: &str, flags: u32) -> Profile {
    if brand == "hyundai" && flags & HYUNDAI_EV != 0 {
        Profile::Ev
    } else {
        Profile::Ice
    }
}

fn floats(mut list: primitive_list::Builder<'_, f32>, values: &[f64]) {
    for (index, value) in (0..).zip(values) {
        list.set(index, *value as f32);
    }
}

/// Snapshot -> ObdData builder. Every Float32 field missing from the snapshot is NaN (unknown), never 0.
pub fn fill(obd: obd_data::Builder<'_>, snapshot: &Snapshot) -> capnp::Result<()> {
    let values = &snapshot.values;
    let dynamic_value::Builder::Struct(mut fields) = obd.into() else {
        return Err(capnp::Error::failed("obdData is not a struct".into()));
    };
    // schema-driven so a new Float32 field cannot default to 0
    for field in fields.get_schema().get_fields()?.iter() {
        if matches!(field.get_type().which(), TypeVariant::Float32) {
            let name = field.get_proto().get_name()?;
            let name = name
                .to_str()
                .map_err(|error| capnp::Error::failed(error.to_string()))?;
            let value = values.numbers.get(name).copied().unwrap_or(f64::NAN);
            fields.set(field, (value as f32).into())?;
        }
    }
    let mut obd = fields.downcast::<obd_data::Owned>();
    obd.set_state(snapshot.state.as_str());
    obd.set_connected(snapshot.connected);
    obd.set_tires_mono_time(snapshot.tires_mono_time);
    obd.set_profile(snapshot.profile);
    // cells count from 1: 0 is unknown
    let cell = |name: &str| values.numbers.get(name).copied().unwrap_or(0.0) as u8;
    obd.set_cell_voltage_max_no(cell("cellVoltageMaxNo"));
    obd.set_cell_voltage_min_no(cell("cellVoltageMinNo"));
    obd.set_deterioration_max_cell_no(cell("deteriorationMaxCellNo"));
    obd.set_deterioration_min_cell_no(cell("deteriorationMinCellNo"));
    let mut tires = obd.reborrow().init_tires(values.tires.len() as u32);
    for (index, (psi, temperature)) in (0..).zip(&values.tires) {
        let mut tire = tires.reborrow().get(index);
        tire.set_pressure_psi(*psi as f32);
        tire.set_temperature_c(*temperature as f32);
    }
    floats(
        obd.reborrow()
            .init_module_temps(values.module_temps.len() as u32),
        &values.module_temps,
    );
    floats(
        obd.reborrow()
            .init_cell_voltages(values.cell_voltages.len() as u32),
        &values.cell_voltages,
    );
    floats(
        obd.reborrow()
            .init_module_deterioration(values.module_deterioration.len() as u32),
        &values.module_deterioration,
    );
    let mut raw = obd.init_raw(snapshot.raw.len() as u32);
    for (index, response) in (0..).zip(&snapshot.raw) {
        let mut entry = raw.reborrow().get(index);
        entry.set_ecu(response.ecu);
        entry.set_did(response.did);
        entry.set_data(&response.data);
        entry.set_mono_time(response.mono_time);
    }
    Ok(())
}

/// One serialized obdData event.
pub fn event(snapshot: &Snapshot, mono_time: u64) -> capnp::Result<Vec<u8>> {
    let mut message = capnp::message::Builder::new_default();
    let mut event = message.init_root::<event::Builder<'_>>();
    event.set_log_mono_time(mono_time);
    event.set_valid(true);
    fill(event.init_obd_data(), snapshot)?;
    Ok(capnp::serialize::write_message_to_words(&message))
}

#[cfg(test)]
mod tests {
    //! obd/tests/test_obdd.py: test_fill_into_capnp_nan_for_unknown, the fill part of the ICE test, profile_of.
    use super::*;
    use crate::{
        decode::{decode_all, Values},
        fixtures::{latest, r0924},
        obdd::Raw,
    };
    use capnp::message::{Reader, ReaderOptions};
    use capnp::serialize::OwnedSegments;

    fn snapshot(values: Values, state: &str, raw: Vec<Raw>) -> Snapshot {
        Snapshot {
            values,
            state: state.into(),
            connected: state == "polling",
            profile: "ev",
            tires_mono_time: 7,
            raw,
        }
    }

    fn sent(snapshot: &Snapshot) -> Reader<OwnedSegments> {
        let bytes = event(snapshot, 123).unwrap();
        capnp::serialize::read_message(&mut bytes.as_slice(), ReaderOptions::new()).unwrap()
    }

    fn obd(message: &Reader<OwnedSegments>) -> obd_data::Reader<'_> {
        let event = message.get_root::<event::Reader<'_>>().unwrap();
        assert!(event.get_valid() && event.get_log_mono_time() == 123);
        match event.which().unwrap() {
            event::Which::ObdData(obd) => obd.unwrap(),
            _ => panic!("not an obdData event"),
        }
    }

    #[test]
    fn fill_into_capnp_nan_for_unknown() {
        let replies = latest(&r0924());
        let values = decode_all(
            &replies
                .iter()
                .map(|(key, payload)| (*key, payload.as_slice()))
                .collect(),
        );
        let raw = vec![Raw {
            ecu: 0x7A0,
            did: 0xC00B,
            data: vec![1, 2],
            mono_time: 5,
        }];
        let message = sent(&snapshot(values, "polling", raw));
        let o = obd(&message);
        assert!(o.get_state().unwrap() == "polling" && o.get_connected());
        assert!(o.get_profile().unwrap() == "ev" && o.get_tires_mono_time() == 7);
        let tires = o.get_tires().unwrap();
        let psi: Vec<f32> = tires
            .iter()
            .map(|t| (t.get_pressure_psi() * 10.0).round() / 10.0)
            .collect();
        assert_eq!(psi, [34.8, 34.6, 38.6, 38.2]);
        let temperatures: Vec<f32> = tires.iter().map(|t| t.get_temperature_c()).collect();
        assert_eq!(temperatures, [32.0, 32.0, 29.0, 29.0]);
        assert!((o.get_soc_bms() - 91.5).abs() < 1e-4 && o.get_cell_voltage_max_no() == 178);
        assert_eq!(
            (
                o.get_cell_voltage_min_no(),
                o.get_deterioration_min_cell_no()
            ),
            (13, 84)
        );
        assert_eq!(o.get_module_temps().unwrap().len(), 16);
        assert_eq!(o.get_cell_voltages().unwrap().len(), 192);
        assert!((o.get_cell_voltages().unwrap().get(191) - 4.06).abs() < 1e-5);
        assert_eq!(o.get_module_deterioration().unwrap().len(), 32);
        assert!((o.get_deterioration_min() - 96.8).abs() < 1e-4);
        let raw = o.get_raw().unwrap().get(0);
        let data = raw.get_data().unwrap();
        assert_eq!(
            (raw.get_ecu(), raw.get_did(), data, raw.get_mono_time()),
            (0x7A0, 0xC00B, &[1_u8, 2][..], 5)
        );

        let message = sent(&snapshot(Values::default(), "searching", Vec::new()));
        let o = obd(&message);
        assert!(o.get_state().unwrap() == "searching" && !o.get_connected());
        assert!(o.get_soc_bms().is_nan() && o.get_outdoor_temp().is_nan());
        assert!(o.get_requested_charge_current().is_nan() && o.get_deterioration_max().is_nan());
        assert!(o.get_tires().unwrap().is_empty() && o.get_cell_voltages().unwrap().is_empty());
        assert!(
            o.get_module_deterioration().unwrap().is_empty() && o.get_raw().unwrap().is_empty()
        );
        assert_eq!(
            (
                o.get_cell_voltage_min_no(),
                o.get_deterioration_max_cell_no()
            ),
            (0, 0)
        );
    }

    #[test]
    fn no_float_field_defaults_to_zero() {
        let message = sent(&snapshot(Values::default(), "off", Vec::new()));
        let dynamic_value::Reader::Struct(fields) = obd(&message).into() else {
            panic!("obdData is a struct");
        };
        let mut floats = 0;
        for field in fields.get_schema().get_fields().unwrap().iter() {
            if matches!(field.get_type().which(), TypeVariant::Float32) {
                let dynamic_value::Reader::Float32(value) = fields.get(field).unwrap() else {
                    panic!("Float32 field");
                };
                assert!(value.is_nan(), "{:?}", field.get_proto().get_name());
                floats += 1;
            }
        }
        assert_eq!(floats, 39); // 32 EV values + 7 Mode 01 values
    }

    #[test]
    fn ice_values_fill_the_mode01_fields() {
        let mut values = Values::default();
        values.numbers.insert("engineRpm", 800.0);
        let raw = vec![Raw {
            ecu: 0x7E0,
            did: 0xF40C,
            data: vec![0x0C, 0x80],
            mono_time: 5,
        }];
        let mut ice = snapshot(values, "polling", raw);
        ice.profile = "ice";
        let message = sent(&ice);
        let o = obd(&message);
        assert!(o.get_profile().unwrap() == "ice" && o.get_engine_rpm() == 800.0);
        assert!(o.get_soc_bms().is_nan() && o.get_raw().unwrap().get(0).get_did() == 0xF40C);
    }

    #[test]
    fn profile_of_hyundai_ev_only() {
        let (hybrid, canfd_hda2) = (1 << 10, 1 << 5);
        assert_eq!(profile_of("hyundai", HYUNDAI_EV | canfd_hda2), Profile::Ev);
        assert_eq!(profile_of("hyundai", hybrid), Profile::Ice);
        assert_eq!(profile_of("hyundai", 0), Profile::Ice);
        assert_eq!(profile_of("toyota", HYUNDAI_EV), Profile::Ice); // flag bits mean nothing for another brand
    }
}
