use crate::{number::timestamp_seconds, radar::Radar, Error};
use serde::Deserialize;

mod evidence;
use evidence::{Evidence, Observation};

#[derive(Clone, Copy, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct StopInput {
    pub stopping: bool,
    pub speed: f64,
    pub mono_time_ns: u64,
    pub valid: bool,
}

#[derive(Debug, Default)]
pub struct StoppingLeadFilter {
    leads: [Option<Evidence>; 2],
    last_time: [Option<f64>; 2],
    pub held_mask: u8,
}

impl StoppingLeadFilter {
    pub fn update(&mut self, radar: &Radar, input: StopInput) -> Result<Radar, Error> {
        self.update_with_live(radar, input, 0, 0)
    }

    /// Only roles actually refreshed by liveTracks have a newer observation.
    pub(crate) fn update_with_live(
        &mut self,
        radar: &Radar,
        input: StopInput,
        live_ns: u64,
        live_mask: u8,
    ) -> Result<Radar, Error> {
        self.held_mask = 0;
        if !input.stopping || !input.valid || !input.speed.is_finite() || input.mono_time_ns == 0 {
            self.leads = [None, None];
            self.last_time = [None, None];
            return Ok(*radar);
        }
        for (index, lead) in [&radar.lead_one, &radar.lead_two].into_iter().enumerate() {
            let stamp = if live_mask & (1 << index) != 0 {
                live_ns
            } else {
                input.mono_time_ns
            };
            let now = timestamp_seconds(stamp)?;
            if stamp == 0 || self.last_time[index].is_some_and(|t| (now - t).abs() > 0.20 + 1e-6) {
                self.leads[index] = None;
                self.last_time[index] = None;
                if stamp == 0 {
                    continue;
                }
            }
            let fresh = self.last_time[index].is_none_or(|last| now > last);
            if fresh {
                self.last_time[index] = Some(now);
            }
            let observation = Observation {
                speed: input.speed.abs(),
                now,
                fresh,
            };
            let (evidence, held) = evidence::hold(self.leads[index].take(), lead, observation);
            self.leads[index] = evidence;
            if held {
                self.held_mask |= 1 << index;
            }
        }
        let mut output = *radar;
        for (index, lead) in [&mut output.lead_one, &mut output.lead_two]
            .into_iter()
            .enumerate()
        {
            if self.held_mask & (1 << index) != 0 {
                lead.v_lead = 0.;
                lead.v_lead_k = 0.;
                lead.a_lead = 0.;
                lead.a_lead_k = 0.;
                lead.j_lead = 0.;
            }
        }
        Ok(output)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::lead::Lead;

    fn input(ms: u64) -> StopInput {
        StopInput {
            stopping: true,
            speed: 0.,
            mono_time_ns: ms * 1_000_000,
            valid: true,
        }
    }

    fn radar() -> Radar {
        let lead = |id| Lead {
            status: true,
            radar: true,
            radar_track_id: id,
            d_rel: 10.,
            v_rel: 0.1,
            v_lead: 0.1,
            ..Lead::default()
        };
        Radar {
            lead_one: lead(1),
            lead_two: lead(2),
            ..Radar::default()
        }
    }

    #[test]
    fn a_live_update_cannot_confirm_a_stop_for_the_other_lead() -> Result<(), Error> {
        for mask in [1, 2] {
            let mut filter = StoppingLeadFilter::default();
            let radar = radar();
            filter.update(&radar, input(1000))?;
            filter.update(&radar, input(1100))?;
            let out = filter.update_with_live(&radar, input(1100), 1_200_000_000, mask)?;
            assert_eq!(filter.held_mask, mask);
            assert_eq!(out.lead_one.v_lead == 0., mask == 1);
            assert_eq!(out.lead_two.v_lead == 0., mask == 2);
            filter.update(&radar, input(1200))?;
            assert_eq!(filter.held_mask, 3);
        }
        Ok(())
    }

    #[test]
    fn leaving_a_stop_requires_distinct_opening_samples_per_lead() -> Result<(), Error> {
        let mut filter = StoppingLeadFilter::default();
        let mut radar = radar();
        for ms in [1000, 1100, 1200] {
            filter.update(&radar, input(ms))?;
        }
        assert_eq!(filter.held_mask, 3);
        radar.lead_one.d_rel += 0.2;
        radar.lead_two.d_rel += 0.2;
        filter.update(&radar, input(1250))?;
        filter.update_with_live(&radar, input(1250), 1_350_000_000, 2)?;
        assert_eq!(filter.held_mask, 1);
        filter.update(&radar, input(1350))?;
        assert_eq!(filter.held_mask, 0);
        Ok(())
    }
}
