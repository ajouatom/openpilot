use crate::{
    estimator::{Estimator, Evaluation},
    wire, Error,
};
use openpilot_messaging::state::State;
pub const TOPICS: [&str; 5] = [
    "livePose",
    "liveCalibration",
    "carState",
    "controlsState",
    "carControl",
];
pub struct Actions {
    pub valid: bool,
    pub publish: bool,
    pub persist: bool,
    pub evaluation: Option<Evaluation>,
}
pub fn step(estimator: &mut Estimator, state: &State) -> Result<Actions, Error> {
    let valid = state.all_checks(&[])?;
    if valid {
        let mut topics = state
            .topics()
            .iter()
            .filter(|topic| topic.updated)
            .collect::<Vec<_>>();
        // Stable timestamp sorting preserves the original subscription insertion order on ties.
        topics.sort_by_key(|topic| topic.log_mono_time);
        for topic in topics {
            let (time, input) = wire::input(topic.event()?)?;
            estimator.motion.handle(time, input);
        }
        estimator.update_points();
    }
    let publish = state.frame() % 5 == 0;
    let evaluation = if valid && publish {
        estimator.evaluate(false)?
    } else {
        None
    };
    Ok(Actions {
        valid,
        publish,
        persist: valid && publish && state.frame() % 1200 == 0,
        evaluation,
    })
}

#[cfg(test)]
mod tests {
    use super::{step, Error, Estimator, State, TOPICS};

    #[test]
    fn the_first_invalid_publication_cannot_overwrite_live_delay() -> Result<(), Error> {
        let mut state = State::new(&TOPICS, Default::default())?;
        state.update(1., &[])?;
        assert_eq!(state.frame(), 0);
        let mut estimator = Estimator::new(Default::default(), 0.2)?;
        estimator.reset(0.35, 5)?;
        let actions = step(&mut estimator, &state)?;
        assert!(actions.publish && !actions.valid);
        assert!(!actions.persist && actions.evaluation.is_none());
        assert_eq!(estimator.blocks.valid_blocks, 5);
        Ok(())
    }
}
