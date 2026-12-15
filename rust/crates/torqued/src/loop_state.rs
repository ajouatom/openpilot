use crate::{estimator::Estimator, wire, Error, Fit};
use openpilot_messaging::state::State;
pub const TOPICS: [&str; 6] = [
    "carControl",
    "carOutput",
    "carState",
    "liveCalibration",
    "livePose",
    "liveDelay",
];
pub struct Actions {
    pub valid: bool,
    pub publish: bool,
    pub persist: bool,
}

impl Actions {
    // message() samples the buckets and advances the filters. A coincident
    // save must use that very estimate, with points added only for storage.
    pub fn emit(
        &self,
        estimator: &mut Estimator,
        fit: &mut impl Fit,
        debug: bool,
        clock: impl FnOnce() -> Result<u64, Error>,
        send: impl FnOnce(&[u8]) -> Result<(), Error>,
    ) -> Result<Option<Vec<u8>>, Error> {
        if !self.publish && !self.persist {
            return Ok(None);
        }
        let mut packet = estimator.message(fit, debug || !self.publish)?;
        let now = clock()?;
        let mut bytes = wire::encode(&packet, now, self.valid)?;
        if self.publish {
            send(&bytes)?;
        }
        if !self.persist {
            return Ok(None);
        }
        if packet.points.is_none() {
            packet.points = Some(estimator.buckets.points());
            bytes = wire::encode(&packet, now, self.valid)?;
        }
        Ok(Some(bytes))
    }
}

pub fn step(estimator: &mut Estimator, state: &State) -> Result<Actions, Error> {
    let valid = state.all_checks(&[])?;
    if valid {
        for name in TOPICS {
            let topic = state.topic(name)?;
            if topic.updated {
                estimator.handle(wire::input(topic.event()?)?)?;
            }
        }
    }
    Ok(Actions {
        valid,
        publish: state.frame() % 5 == 0,
        persist: state.frame() % 240 == 0,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        estimator::{Car, Identity},
        random::RandomState,
    };
    use capnp::{message::ReaderOptions, serialize};
    use openpilot_cereal::log_capnp::event;
    use std::io::Cursor;

    struct FitCount {
        calls: u32,
        offset: f64,
    }

    impl Fit for FitCount {
        fn estimate(&mut self, rows: &[[f64; 3]]) -> Result<[f64; 3], Error> {
            self.calls += 1;
            assert_eq!(rows.len(), 600);
            Ok([2., self.offset, 0.1])
        }
    }

    fn trained() -> Estimator {
        let car = Car {
            identity: Identity {
                fingerprint: String::new(),
                tuning: 3,
                torque: Some([0.1, 2.]),
            },
            allowed_brand: true,
        };
        let mut estimator = Estimator::new(car, (true, false), RandomState::seeded(1));
        for _ in 0..75 {
            for x in [-0.4, -0.25, -0.15, -0.05, 0.05, 0.15, 0.25, 0.4] {
                estimator.buckets.add(x, 2. * x);
            }
        }
        assert!(estimator.buckets.valid());
        estimator
    }

    fn inspect(bytes: &[u8]) -> Result<(f32, u32), Error> {
        let reader = serialize::read_message(Cursor::new(bytes), ReaderOptions::new())?;
        let root = reader.get_root::<event::Reader>()?;
        assert!(root.get_valid());
        assert_eq!(root.get_log_mono_time(), 42);
        let event::LiveTorqueParameters(value) = root.which()? else {
            return Err(Error::Contract("expected a torque packet"));
        };
        let message = value?;
        assert!(message.get_live_valid());
        Ok((message.get_decay(), message.get_points()?.len()))
    }

    #[test]
    fn publish_and_save_share_one_estimate_and_timestamp() -> Result<(), Error> {
        let actions = Actions {
            valid: true,
            publish: true,
            persist: true,
        };
        for debug in [false, true] {
            let mut estimator = trained();
            let mut fit = FitCount {
                calls: 0,
                offset: 0.1,
            };
            let mut live = Vec::new();
            let send = |bytes: &[u8]| {
                live.extend_from_slice(bytes);
                Ok(())
            };
            let save = actions.emit(&mut estimator, &mut fit, debug, || Ok(42), send)?;
            let saved = save.unwrap();
            assert_eq!(fit.calls, 1);
            assert_eq!(estimator.decay, 50.05);
            let points = if debug { 600 } else { 0 };
            assert_eq!(inspect(&live)?, (50.05, points));
            assert_eq!(inspect(&saved)?, (50.05, 600));
            if debug {
                assert_eq!(live, saved);
            }
        }
        Ok(())
    }

    #[test]
    fn unusable_fit_does_not_enter_the_filter() -> Result<(), Error> {
        for offset in [f64::INFINITY, f64::MAX, f64::NAN] {
            let mut estimator = trained();
            let mut fit = FitCount { calls: 0, offset };
            let packet = estimator.message(&mut fit, false)?;
            assert!(!packet.live_valid);
            assert_eq!(packet.filtered, [2., 0., 0.1]);
            assert_eq!(packet.count, 0);
        }
        Ok(())
    }
}
