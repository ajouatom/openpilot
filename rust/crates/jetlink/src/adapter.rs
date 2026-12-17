use crate::{contract, Deadline, Error};
use openpilot_modeld::{parse::RawOutputs, prediction::DrivingPrediction};
use std::collections::BTreeMap;

pub struct Adapter {
    audit_start: Option<usize>,
    pub(crate) lane_audit: Option<[f32; 7]>,
    previous_desire: [f32; 8],
    reset_next: bool,
    slices: BTreeMap<String, [usize; 2]>,
    output_count: usize,
    plan: [usize; 2],
    hidden: Option<[usize; 2]>,
    previous_features: Vec<f32>,
    /// A navigation graph (N16): `navigation` follows the 12 scalars.
    navigation: bool,
}
impl Adapter {
    pub fn new() -> Result<Self, Error> {
        Self::for_spec(&crate::model_spec::ModelSpec::parse(
            contract::CONTRACT_JSON.as_bytes(),
        )?)
    }
    pub fn for_spec(spec: &crate::model_spec::ModelSpec) -> Result<Self, Error> {
        spec.validate()?;
        let mut slices: BTreeMap<String, [usize; 2]> = spec
            .output_slices
            .keys()
            .map(|name| Ok((name.clone(), spec.range(name)?)))
            .collect::<Result<_, Error>>()?;
        // LS2's extra logits have no verified mapping to local signal/stop or
        // lane control. Preserve the full wire shape and both navigation inputs.
        if spec.sha256 == crate::jetson_pick::LS2_SHA {
            slices.remove("noo_aux");
        }
        // T6w5's auxiliary values stay on the wire until their control
        // semantics have been verified against the local NOO filter.
        let audit_start = if spec.sha256 == crate::jetson_pick::T6W5_SHA {
            slices
                .remove("noo_aux")
                .filter(|[a, b]| b.checked_sub(*a) == Some(17))
                .map(|[a, _]| a + 10)
        } else {
            None
        };
        // Original get_action consumes action[0,0:2]; retain all raw values on the wire.
        if let Some(section) = slices.get_mut("action") {
            section[1] = section[0] + 2;
        }
        Ok(Self {
            audit_start,
            lane_audit: None,
            hidden: if spec.stateful() {
                None
            } else {
                Some(spec.range("hidden_state")?)
            },
            previous_features: if spec.stateful() {
                Vec::new()
            } else {
                vec![0.; spec.range("hidden_state")?[1] - spec.range("hidden_state")?[0]]
            },
            previous_desire: [0.0; 8],
            navigation: spec.navigation(),
            reset_next: true,
            plan: slices["plan"],
            slices,
            output_count: spec.output_count()?,
        })
    }
    pub fn reset(&mut self) {
        self.lane_audit = None;
        self.previous_desire.fill(0.0);
        self.previous_features.fill(0.0);
        self.reset_next = true;
    }
    pub fn reset_next(&self) -> bool {
        self.reset_next
    }
    pub fn prepare(
        &mut self,
        warped: &[u8],
        mut desire: [f32; 8],
        traffic: [f32; 2],
        action: [f32; 2],
        prepare_only: bool,
    ) -> Result<Option<[f32; 12]>, Error> {
        if prepare_only {
            self.reset();
            return Ok(None);
        }
        if warped.len() != contract::WARPED_BYTES {
            return Err(Error::Contract("warped camera shape"));
        }
        desire[0] = 0.0;
        let mut packed = [0.0; 12];
        for i in 0..8 {
            if !desire[i].is_finite() {
                return Err(Error::Contract("nonfinite desire"));
            }
            packed[i] = if desire[i] - self.previous_desire[i] > 0.99 {
                desire[i]
            } else {
                0.0
            };
        }
        packed[8..10].copy_from_slice(&traffic);
        packed[10..12].copy_from_slice(&action);
        contract::check_input(warped, &packed)?;
        // Only accepted inputs consume a rising desire pulse.
        self.previous_desire = desire;
        Ok(Some(packed))
    }
    pub fn prepare_session(
        &mut self,
        warped: &[u8],
        desire: [f32; 8],
        traffic: [f32; 2],
        action: [f32; 2],
        navigation: &[f32; crate::model_spec::NAVIGATION_FLOATS],
        packed_count: usize,
    ) -> Result<Vec<f32>, Error> {
        let extra = if self.navigation {
            crate::model_spec::NAVIGATION_FLOATS
        } else {
            self.previous_features.len()
        };
        // Only a graph without navigation can send the scalars alone.
        if packed_count != 12 + extra && (self.navigation || packed_count != 12) {
            return Err(Error::Contract("session recurrent packed size"));
        }
        if self.navigation && !navigation.iter().all(|v| v.is_finite()) {
            return Err(Error::Contract("navigation input finite"));
        }
        let controls = self
            .prepare(warped, desire, traffic, action, false)?
            .ok_or(Error::Contract("prepared controls missing"))?;
        let mut packed = Vec::with_capacity(packed_count);
        packed.extend_from_slice(&controls);
        if packed_count > 12 {
            if self.navigation {
                packed.extend_from_slice(navigation);
            } else {
                packed.extend_from_slice(&self.previous_features);
            }
        }
        Ok(packed)
    }
    pub fn parse(
        &mut self,
        output: &[f32],
        deadline: Deadline,
    ) -> Result<DrivingPrediction, Error> {
        self.lane_audit = None;
        deadline.remaining()?;
        if output.len() != self.output_count || !output.iter().all(|v| v.is_finite()) {
            return Err(Error::Contract("selected model output shape/finite"));
        }
        let mut plan = self.plan;
        if plan[1] - plan[0] == 4955 {
            let winner = crate::plan_hypothesis::winner(std::array::from_fn(|i| {
                output[plan[0] + i * 991 + 990]
            }));
            plan[0] += winner * 991;
            plan[1] = plan[0] + 990;
        }
        *self.slices.get_mut("plan").expect("validated plan") = plan;
        let parsed = DrivingPrediction::parse(&RawOutputs::new(output, &self.slices)?)?;
        if let Some([start, stop]) = self.hidden {
            self.previous_features.copy_from_slice(&output[start..stop]);
        }
        self.reset_next = false;
        deadline.remaining()?;
        // Keep these logits out of DrivingPrediction, even for accepted frames.
        self.lane_audit = self
            .audit_start
            .and_then(|i| output.get(i..i + 7)?.try_into().ok());
        Ok(parsed)
    }
}

#[cfg(test)]
mod n16_tests {
    use super::*;

    #[test]
    fn springbok_sends_no_navigation_and_reads_the_entire_graph() {
        let spec = crate::jetson_pick::springbok_spec().unwrap();
        let mut adapter = Adapter::for_spec(&spec).unwrap();
        let warped = vec![0; contract::WARPED_BYTES];
        let pack = |a: &mut Adapter, nav, size| {
            a.prepare_session(
                &warped,
                [0.; 8],
                [1., 0.],
                [0.2, 0.],
                &[nav; crate::model_spec::NAVIGATION_FLOATS],
                size,
            )
        };
        let first = pack(&mut adapter, 0., 12).unwrap();
        assert_eq!(first.len(), 12);
        adapter.reset();
        assert_eq!(pack(&mut adapter, 1., 12).unwrap(), first);
        assert!(pack(&mut adapter, 1., 59).is_err());
        let output = vec![0.01; spec.output_count().unwrap()];
        let deadline = Deadline::after(std::time::Duration::from_secs(1)).unwrap();
        assert!(adapter.parse(&output, deadline).unwrap().noo_aux.is_none());
        assert!(adapter.lane_audit.is_none());
        assert!(adapter.parse(&output[..2066], deadline).is_err());
    }

    #[test]
    fn t6w5_keeps_full_output_size_without_consuming_the_auxiliary_head() {
        let spec = crate::jetson_pick::t6w5_spec().unwrap();
        let mut adapter = Adapter::for_spec(&spec).unwrap();
        let mut output = vec![0.01; spec.output_count().unwrap()];
        let [start, end] = spec.range("noo_aux").unwrap();
        output[start..end].fill(1.);
        let deadline = Deadline::after(std::time::Duration::from_secs(1)).unwrap();
        assert!(adapter.parse(&output[..start], deadline).is_err());
        assert_eq!(adapter.parse(&output, deadline).unwrap().noo_aux, None);

        assert_eq!(adapter.lane_audit, Some([1.; 7]));
        output[start + 9] = 9.;
        output[start + 10] = -2.;
        output[end - 1] = 5.;
        assert!(adapter.parse(&output, deadline).unwrap().noo_aux.is_none());
        assert_eq!(adapter.lane_audit, Some([-2., 1., 1., 1., 1., 1., 5.]));
        output[end - 1] = f32::NAN;
        assert!(adapter.parse(&output, deadline).is_err());
        assert_eq!(adapter.lane_audit, None);
        output[start..end].fill(1.);
        let mut other = spec;
        other.sha256 = "a".repeat(64);
        let mut adapter = Adapter::for_spec(&other).unwrap();
        assert_eq!(
            adapter.parse(&output, deadline).unwrap().noo_aux,
            Some([1.; 17])
        );
        assert_eq!(adapter.lane_audit, None);
    }

    #[test]
    fn rejected_frames_leave_the_next_desire_pulse_intact() {
        let mut adapter = Adapter::new().unwrap();
        let warped = vec![0; contract::WARPED_BYTES];
        let mut pack = |desire, action| adapter.prepare(&warped, desire, [1., 0.], action, false);
        let mut left = [0.; 8];
        left[3] = 1.;
        assert!(pack(left, [f32::NAN, 0.]).is_err());
        let mut invalid = left;
        invalid[3] = f32::NAN;
        assert!(pack(invalid, [0.; 2]).is_err());
        let first = pack(left, [0.; 2]).unwrap().unwrap();
        let next = pack(left, [0.; 2]).unwrap().unwrap();
        assert_eq!((first[3], next[3]), (1., 0.));
    }

    #[test]
    fn n16_rejects_a_missing_navigation_vector_before_updating_desire() {
        let spec = crate::model_spec::ModelSpec::parse(include_bytes!("../data/n16.json")).unwrap();
        let mut adapter = Adapter::for_spec(&spec).unwrap();
        let warped = vec![0; contract::WARPED_BYTES];
        let nav = [0.; crate::model_spec::NAVIGATION_FLOATS];
        let mut right = [0.; 8];
        right[4] = 1.;
        let mut pack = |n| adapter.prepare_session(&warped, right, [1., 0.], [0.; 2], &nav, n);
        assert!(pack(12).is_err());
        let full = pack(12 + nav.len()).unwrap();
        assert_eq!(full[4], 1.);
    }

    #[test]
    fn n16_outputs_parse_and_navigation_rides_after_the_scalars() {
        let spec = crate::model_spec::ModelSpec::parse(include_bytes!("../data/n16.json")).unwrap();
        let mut adapter = Adapter::for_spec(&spec).unwrap();
        let warped = vec![0u8; contract::WARPED_BYTES];
        let mut navigation = [0f32; crate::model_spec::NAVIGATION_FLOATS];
        navigation[15] = 1.;
        navigation[46] = 2.5;
        let packed = adapter
            .prepare_session(
                &warped,
                [0.; 8],
                [1., 0.],
                [0.2, 0.],
                &navigation,
                12 + crate::model_spec::NAVIGATION_FLOATS,
            )
            .unwrap();
        assert_eq!(packed.len(), 59);
        assert_eq!(&packed[12..], &navigation);
        let output = vec![0.01f32; spec.output_count().unwrap()];
        let deadline = crate::Deadline(crate::now_ns() + 1_000_000_000);
        adapter.parse(&output, deadline).expect("N16 output parses");
    }
}
