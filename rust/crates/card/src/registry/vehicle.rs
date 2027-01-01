use super::Interface;
use crate::{
    core::{ApplyInput, ApplyOutput, Error, Message, Vehicle},
    firmware_query::StartupIo,
};
use openpilot_can::Packet;
use openpilot_cereal::car_capnp::car_state;

impl Vehicle for Interface {
    fn set_speedcam_context(&mut self, engaged: bool, cruise_kph: f64) {
        if let Self::Hyundai(vehicle) = self {
            vehicle.state.speedcam_engaged = engaged;
            vehicle.state.speedcam_v_cruise = cruise_kph;
        }
    }
    fn speedcam_gas_tok_consumed(&self) -> bool {
        if let Self::Hyundai(vehicle) = self {
            vehicle.state.speedcam_gas_tok_consumed
        } else {
            false
        }
    }
    fn invalid_can_messages(&self) -> Vec<String> {
        if let Self::Hyundai(vehicle) = self {
            let inputs = &vehicle.state.inputs;
            let mut names = inputs.pt.invalid_messages();
            names.extend(inputs.cam.invalid_messages());
            if let Some(alt) = &inputs.alt {
                names.extend(alt.invalid_messages());
            }
            if let Some(pedal) = &inputs.pedal {
                names.extend(pedal.invalid_messages());
            }
            names
        } else if let Self::Volkswagen(vehicle) = self {
            let mut names = vehicle.state.pt.invalid_messages();
            names.extend(vehicle.state.camera.invalid_messages());
            names
        } else if let Self::Tesla(vehicle) = self {
            let state = &vehicle.state;
            let mut names = state.party.invalid_messages();
            names.extend(state.autopilot.invalid_messages());
            for parser in state.vehicle.iter().chain(&state.body) {
                names.extend(parser.invalid_messages());
            }
            names
        } else {
            Vec::new()
        }
    }
    fn take_urgent(&mut self) -> Vec<openpilot_can::Frame> {
        if let Self::Tesla(vehicle) = self {
            vehicle.take_urgent()
        } else {
            Vec::new()
        }
    }
    fn gesture(
        &mut self,
        state: car_state::Builder<'_>,
        packets: &[Packet],
        subscribers: &openpilot_messaging::state::State,
        now_ns: u64,
    ) -> Result<Option<&'static str>, Error> {
        if let Self::Tesla(vehicle) = self {
            Ok(vehicle.gesture(state, packets, subscribers, now_ns)?)
        } else {
            Ok(None)
        }
    }
    fn sync_speed(
        &mut self,
        state: car_state::Builder<'_>,
        press: Option<crate::brands::tesla::speed_sync::Press>,
        now_ns: u64,
    ) -> Result<(), Error> {
        if let Self::Tesla(vehicle) = self {
            vehicle.sync_speed(state, press, now_ns)?;
        }
        Ok(())
    }
    fn stock_adopt_kph(&self) -> f64 {
        if let Self::Hyundai(vehicle) = self {
            vehicle.state.stock_adopt.kph
        } else {
            0.
        }
    }
    fn take_param_writes(&mut self) -> Vec<(String, Vec<u8>)> {
        if let Self::Gm(vehicle) = self {
            vehicle.take_param_writes()
        } else {
            Vec::new()
        }
    }
    fn take_diagnostics(&mut self) -> Vec<String> {
        match self {
            Self::Hyundai(vehicle) => vehicle.take_diagnostics(),
            Self::Tesla(vehicle) => vehicle.take_diagnostics(),
            Self::Mazda(vehicle) => vehicle.take_diagnostics(),
            Self::Nissan(vehicle) => vehicle.take_diagnostics(),
            Self::Chrysler(vehicle) => vehicle.take_diagnostics(),
            Self::Rivian(vehicle) => vehicle.take_diagnostics(),
            Self::Ford(vehicle) => vehicle.take_diagnostics(),
            Self::Subaru(vehicle) => vehicle.take_diagnostics(),
            Self::Toyota(vehicle) => vehicle.take_diagnostics(),
            Self::Gm(vehicle) => vehicle.take_diagnostics(),
            Self::Honda(vehicle) => vehicle.take_diagnostics(),
            Self::Volkswagen(vehicle) => vehicle.take_diagnostics(),
            Self::Body(_) | Self::Mock(_) => Vec::new(),
        }
    }
    fn take_warnings(&mut self) -> Vec<String> {
        match self {
            Self::Hyundai(vehicle) => vehicle.take_warnings(),
            Self::Body(vehicle) => vehicle.take_warnings(),
            Self::Mock(_)
            | Self::Tesla(_)
            | Self::Mazda(_)
            | Self::Nissan(_)
            | Self::Chrysler(_)
            | Self::Rivian(_)
            | Self::Ford(_)
            | Self::Subaru(_)
            | Self::Toyota(_)
            | Self::Gm(_)
            | Self::Honda(_)
            | Self::Volkswagen(_) => Vec::new(),
        }
    }
    fn take_logs(&mut self) -> Vec<crate::core::VehicleLog> {
        match self {
            Self::Hyundai(vehicle) => vehicle.take_logs(),
            Self::Tesla(vehicle) => vehicle.take_logs(),
            Self::Mazda(vehicle) => vehicle.take_logs(),
            Self::Nissan(vehicle) => vehicle.take_logs(),
            Self::Chrysler(vehicle) => vehicle.take_logs(),
            Self::Rivian(vehicle) => vehicle.take_logs(),
            Self::Ford(vehicle) => vehicle.take_logs(),
            Self::Subaru(vehicle) => vehicle.take_logs(),
            Self::Toyota(vehicle) => vehicle.take_logs(),
            Self::Gm(vehicle) => vehicle.take_logs(),
            Self::Honda(vehicle) => vehicle.take_logs(),
            Self::Volkswagen(vehicle) => vehicle.take_logs(),
            Self::Body(_) | Self::Mock(_) => Vec::new(),
        }
    }
    fn update(&mut self, packets: &[Packet], now_ns: u64) -> Result<Message, Error> {
        match self {
            Self::Body(vehicle) => vehicle.update(packets, now_ns),
            Self::Hyundai(vehicle) => Ok(vehicle.update(packets, now_ns)?),
            Self::Mock(vehicle) => vehicle.update(packets, now_ns),
            Self::Tesla(vehicle) => Ok(vehicle.update(packets, now_ns)?),
            Self::Mazda(vehicle) => Ok(vehicle.update(packets, now_ns)?),
            Self::Nissan(vehicle) => Ok(vehicle.update(packets, now_ns)?),
            Self::Chrysler(vehicle) => Ok(vehicle.update(packets, now_ns)?),
            Self::Rivian(vehicle) => Ok(vehicle.update(packets, now_ns)?),
            Self::Ford(vehicle) => Ok(vehicle.update(packets, now_ns)?),
            Self::Subaru(vehicle) => Ok(vehicle.update(packets, now_ns)?),
            Self::Toyota(vehicle) => Ok(vehicle.update(packets, now_ns)?),
            Self::Gm(vehicle) => Ok(vehicle.update(packets, now_ns)?),
            Self::Honda(vehicle) => Ok(vehicle.update(packets, now_ns)?),
            Self::Volkswagen(vehicle) => Ok(vehicle.update(packets, now_ns)?),
        }
    }
    fn init(&mut self, io: &mut impl StartupIo) -> Result<(), Error> {
        match self {
            Self::Body(vehicle) => vehicle.init(io),
            Self::Hyundai(vehicle) => Ok(vehicle.init(io)?),
            Self::Mock(vehicle) => vehicle.init(io),
            Self::Tesla(vehicle) => Ok(vehicle.init(io)?),
            Self::Mazda(vehicle) => Ok(vehicle.init(io)?),
            Self::Nissan(vehicle) => Ok(vehicle.init(io)?),
            Self::Chrysler(vehicle) => Ok(vehicle.init(io)?),
            Self::Rivian(vehicle) => Ok(vehicle.init(io)?),
            Self::Ford(vehicle) => Ok(vehicle.init(io)?),
            Self::Subaru(vehicle) => Ok(vehicle.init(io)?),
            Self::Toyota(vehicle) => Ok(vehicle.init(io)?),
            Self::Gm(vehicle) => Ok(vehicle.init(io)?),
            Self::Honda(vehicle) => Ok(vehicle.init(io)?),
            Self::Volkswagen(vehicle) => Ok(vehicle.init(io)?),
        }
    }
    fn apply(&mut self, input: ApplyInput<'_>) -> Result<ApplyOutput, Error> {
        match self {
            Self::Body(vehicle) => vehicle.apply(input),
            Self::Hyundai(vehicle) => Ok(vehicle.apply(input)?),
            Self::Mock(vehicle) => vehicle.apply(input),
            Self::Tesla(vehicle) => Ok(vehicle.apply(input)?),
            Self::Mazda(vehicle) => Ok(vehicle.apply(input)?),
            Self::Nissan(vehicle) => Ok(vehicle.apply(input)?),
            Self::Chrysler(vehicle) => Ok(vehicle.apply(input)?),
            Self::Rivian(vehicle) => Ok(vehicle.apply(input)?),
            Self::Ford(vehicle) => Ok(vehicle.apply(input)?),
            Self::Subaru(vehicle) => Ok(vehicle.apply(input)?),
            Self::Toyota(vehicle) => Ok(vehicle.apply(input)?),
            Self::Gm(vehicle) => Ok(vehicle.apply(input)?),
            Self::Honda(vehicle) => Ok(vehicle.apply(input)?),
            Self::Volkswagen(vehicle) => Ok(vehicle.apply(input)?),
        }
    }
    fn commit_state(&mut self, state: car_state::Reader<'_>) -> Result<(), Error> {
        match self {
            Self::Body(vehicle) => vehicle.commit_state(state),
            Self::Hyundai(vehicle) => Ok(vehicle.commit_state(state)?),
            Self::Mock(vehicle) => vehicle.commit_state(state),
            Self::Tesla(vehicle) => Ok(vehicle.commit_state(state)?),
            Self::Mazda(vehicle) => Ok(vehicle.commit_state(state)?),
            Self::Nissan(vehicle) => Ok(vehicle.commit_state(state)?),
            Self::Chrysler(vehicle) => Ok(vehicle.commit_state(state)?),
            Self::Rivian(vehicle) => Ok(vehicle.commit_state(state)?),
            Self::Ford(vehicle) => Ok(vehicle.commit_state(state)?),
            Self::Subaru(vehicle) => Ok(vehicle.commit_state(state)?),
            Self::Toyota(vehicle) => Ok(vehicle.commit_state(state)?),
            Self::Gm(vehicle) => Ok(vehicle.commit_state(state)?),
            Self::Honda(vehicle) => Ok(vehicle.commit_state(state)?),
            Self::Volkswagen(vehicle) => Ok(vehicle.commit_state(state)?),
        }
    }
    fn set_soft_hold(&mut self, active: i16) {
        match self {
            Self::Body(vehicle) => vehicle.set_soft_hold(active),
            Self::Hyundai(vehicle) => vehicle.set_soft_hold(active),
            Self::Mock(vehicle) => vehicle.set_soft_hold(active),
            Self::Tesla(vehicle) => vehicle.set_soft_hold(active),
            Self::Mazda(vehicle) => vehicle.set_soft_hold(active),
            Self::Nissan(vehicle) => vehicle.set_soft_hold(active),
            Self::Chrysler(vehicle) => vehicle.set_soft_hold(active),
            Self::Rivian(vehicle) => vehicle.set_soft_hold(active),
            Self::Ford(vehicle) => vehicle.set_soft_hold(active),
            Self::Subaru(vehicle) => vehicle.set_soft_hold(active),
            Self::Toyota(vehicle) => vehicle.set_soft_hold(active),
            Self::Gm(vehicle) => vehicle.set_soft_hold(active),
            Self::Honda(vehicle) => vehicle.set_soft_hold(active),
            Self::Volkswagen(vehicle) => vehicle.set_soft_hold(active),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        identification::{FingerprintSource, Identification},
        registry,
    };
    use openpilot_params::Params;

    /// The canError alert has to say which message a new car does not send.
    #[test]
    fn a_volkswagen_and_a_tesla_name_the_missing_message() {
        for (candidate, missing) in [
            ("VOLKSWAGEN_GOLF_MK7", "Blinkmodi_02 0x366"),
            ("TESLA_MODEL_3", "DI_state 0x286"),
        ] {
            let id = Identification {
                candidate: candidate.into(),
                observed: vec![],
                vin: String::new(),
                firmware: vec![],
                source: FingerprintSource::Fixed,
                exact_match: true,
                cached: false,
                vin_rx_address: None,
                vin_rx_bus: None,
                ecu_responses: vec![],
                fw_query_time: 0.,
                packets: 0,
            };
            let temp = tempfile::tempdir().unwrap();
            let settings = Params::open(temp.path(), "d").unwrap();
            let cp = registry::parameters(&id, &settings, false).unwrap();
            let mut car = Interface::new(registry::Setup {
                identification: &id,
                params_bytes: &capnp::serialize::write_message_to_words(&cp),
                dbc_root: &std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
                    .join("../../../opendbc_repo/opendbc/dbc"),
                settings,
                now_ns: 1_000_000_000,
            })
            .unwrap();
            for mono_time in [1_000_000_000, 4_000_000_000] {
                let frames = vec![];
                car.update(&[Packet { mono_time, frames }], mono_time)
                    .unwrap();
            }
            let names = car.invalid_can_messages();
            assert!(names.iter().any(|name| name == missing), "{names:?}");
        }
    }
}
