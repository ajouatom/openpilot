use crate::{publication::Messages, Error};
use openpilot_cereal::log_capnp::{event, jetlink_frame_status};
use openpilot_jetlink::{
    runtime::Status,
    transition::{Phase, Source},
};
use openpilot_params::Params;
pub fn raw_predictions(
    requested: bool,
    source: Source,
    native: &[u8],
) -> Result<Option<&[u8]>, Error> {
    if !requested {
        return Ok(None);
    }
    match source {
        Source::Native => Ok(Some(native)),
        Source::Jetlink => Err(Error::JetlinkRawPredictionsUnavailable),
    }
}
pub fn persist(
    params: &Params,
    stored: &mut Option<(bool, bool)>,
    status: &Status,
) -> Result<(), Error> {
    let state = (
        status.decision.source == Source::Jetlink,
        status.decision.loss_latched,
    );
    if *stored != Some(state) {
        params.put_bool("JetlinkActive", state.0)?;
        params.put_bool("JetlinkLossLatched", state.1)?;
        *stored = Some(state);
    }
    Ok(())
}
fn fill(
    mut builder: jetlink_frame_status::Builder<'_>,
    status: &Status,
    handoff: Option<u32>,
    standby_guard: bool,
) {
    builder.set_source(match status.decision.source {
        Source::Native => jetlink_frame_status::Source::Native,
        Source::Jetlink => jetlink_frame_status::Source::Jetlink,
    });
    builder.set_phase(match status.decision.phase {
        Phase::Off => "OFF",
        Phase::Preparing => "PREPARING",
        Phase::Ready => "READY",
        Phase::Active => "ACTIVE",
        Phase::Lost => "LOST",
    });
    builder.set_loss_latched(status.decision.loss_latched);
    builder.set_generation(&status.generation);
    builder.set_frame_id(handoff.unwrap_or(status.frame));
    builder.set_execution_ms(status.execution_ms as f32);
    builder.set_validated(status.validated);
    builder.set_native_standby(handoff.is_some());
    builder.set_handoff_mono_time(status.handoff_mono_time);
    builder.set_delay_mono_time(status.delay_mono_time);
    builder.set_standby_guard(standby_guard);
}
pub fn publication(
    messages: &mut Messages,
    status: &Status,
    fresh: bool,
    native_standby: Option<u32>,
    standby_guard: bool,
) -> Result<(), Error> {
    let mut handoff = None;
    if let Some(frame) = native_standby
        .filter(|_| standby_guard && fresh && status.decision.source == Source::Native)
    {
        let model = messages.model.get_root_as_reader::<event::Reader>()?;
        let driving = messages.driving.get_root_as_reader::<event::Reader>()?;
        if let (event::ModelV2(m), event::DrivingModelData(d)) = (model.which()?, driving.which()?)
        {
            if model.get_valid()
                && driving.get_valid()
                && m?.get_frame_id() == frame
                && d?.get_frame_id() == frame
            {
                handoff = Some(frame);
            }
        }
    }
    for message in [
        &mut messages.model,
        &mut messages.driving,
        &mut messages.pose,
    ] {
        let mut root = message.get_root::<event::Builder>()?;
        if !fresh {
            root.set_valid(false);
        }
        let valid = root.reborrow_as_reader().get_valid();
        match root.which()? {
            event::ModelV2(value) => {
                let model = value?;
                let same_frame = model.reborrow_as_reader().get_frame_id() == status.frame;
                let mut link = model.init_jetlink();
                fill(link.reborrow(), status, handoff, standby_guard);
                if valid
                    && fresh
                    && same_frame
                    && status.validated
                    && !status.generation.is_empty()
                    && status.decision.source == Source::Jetlink
                    && status.decision.phase == Phase::Active
                {
                    if let Some(logits) = status
                        .lane_audit
                        .filter(|a| a.iter().all(|x| x.is_finite()))
                    {
                        let mut list = link.init_t6w5_lane_logits(7);
                        for (index, value) in (0..7).zip(logits) {
                            list.set(index, value);
                        }
                    }
                }
            }
            event::DrivingModelData(value) => {
                fill(value?.init_jetlink(), status, handoff, standby_guard)
            }
            event::CameraOdometry(_) => {}
            _ => return Err(Error::Contract("Jetlink publication topic")),
        }
    }
    Ok(())
}

/// Keep display freshness independent of Params' change-only restart flags.
pub struct ModelStatusWriter {
    path: std::path::PathBuf,
    next: f64,
    previous: Option<(bool, String, Option<&'static str>)>,
}
impl ModelStatusWriter {
    pub fn new(path: &std::path::Path) -> Self {
        Self {
            path: path.to_owned(),
            next: 0.0,
            previous: None,
        }
    }
    pub fn update(&mut self, status: &Status, detail: &str, now: f64) -> Result<(), Error> {
        self.update_selected(status, detail, now, openpilot_jetlink::contract::SHA256)
    }
    pub fn update_selected(
        &mut self,
        status: &Status,
        detail: &str,
        now: f64,
        sha256: &str,
    ) -> Result<(), Error> {
        let active = status.decision.source == Source::Jetlink;
        let error = if active {
            String::new()
        } else {
            detail.chars().take(240).collect()
        };
        let warning = status.link_warning.filter(|warning| {
            (0.0..openpilot_jetlink::runtime::LINK_WARNING_SECS)
                .contains(&(now - warning.observed_at))
        });
        let current = (active, error, warning.map(|warning| warning.kind));
        if self.previous.as_ref() == Some(&current) && now < self.next {
            return Ok(());
        }
        openpilot_jetlink::status::write(
            &self.path,
            &serde_json::json!({
                "active":active,"updated":now,"error":current.1,"generation":status.generation,
            "ready":matches!(status.decision.phase,Phase::Ready|Phase::Active),"sha256":sha256,
            "model":openpilot_jetlink::status::model_name(sha256),
                "frame_id":status.frame,"validated":status.validated,"link_warning":warning,
            }),
        )?;
        self.previous = Some(current);
        self.next = now + 1.0;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use capnp::message::Builder;
    use openpilot_jetlink::transition::Decision;

    fn messages(driving_frame: u32) -> Messages {
        let mut model = Builder::new_default();
        let mut root = model.init_root::<event::Builder>();
        root.set_valid(true);
        root.init_model_v2().set_frame_id(42);
        let mut driving = Builder::new_default();
        let mut root = driving.init_root::<event::Builder>();
        root.set_valid(true);
        root.init_driving_model_data().set_frame_id(driving_frame);
        let mut pose = Builder::new_default();
        pose.init_root::<event::Builder>().init_camera_odometry();
        Messages {
            model,
            driving,
            pose,
        }
    }

    #[test]
    fn marks_only_the_valid_same_frame_native_handoff_in_both_messages() {
        let mut status = Status {
            decision: Decision {
                source: Source::Native,
                phase: Phase::Preparing,
                loss_latched: false,
                reset_required: false,
            },
            generation: "jetson".into(),
            handoff_mono_time: 900_000_000,
            delay_mono_time: 899_000_000,
            frame: 41,
            execution_ms: 48.,
            validated: false,
            link_warning: None,
            lane_audit: None,
        };
        for (source, fresh, driving_frame, handoff, expected) in [
            (Source::Native, true, 42, Some(42), true),
            (Source::Native, true, 42, None, false),
            (Source::Native, false, 42, Some(42), false),
            (Source::Native, true, 43, Some(42), false),
            (Source::Jetlink, true, 42, Some(42), false),
        ] {
            status.decision.source = source;
            let mut messages = messages(driving_frame);
            publication(&mut messages, &status, fresh, handoff, true).unwrap();
            let model = messages
                .model
                .get_root_as_reader::<event::Reader>()
                .unwrap();
            let driving = messages
                .driving
                .get_root_as_reader::<event::Reader>()
                .unwrap();
            let (event::ModelV2(model), event::DrivingModelData(driving)) =
                (model.which().unwrap(), driving.which().unwrap())
            else {
                panic!("model topics changed");
            };
            for wire in [
                model.unwrap().get_jetlink().unwrap(),
                driving.unwrap().get_jetlink().unwrap(),
            ] {
                assert_eq!(wire.get_native_standby(), expected);
                assert_eq!(wire.get_handoff_mono_time(), 900_000_000);
                assert_eq!(wire.get_delay_mono_time(), 899_000_000);
                assert!(wire.get_standby_guard());
                assert_eq!(wire.get_frame_id(), if expected { 42 } else { 41 });
                assert_eq!(wire.get_phase().unwrap(), "PREPARING");
            }
        }
    }

    #[test]
    fn lane_audit_is_scoped_to_accepted_model_frames() {
        for (source, frame, fresh, validated, expected) in [
            (Source::Jetlink, 42, true, true, 7),
            (Source::Jetlink, 41, true, true, 0),
            (Source::Jetlink, 42, false, true, 0),
            (Source::Native, 42, true, true, 0),
            (Source::Jetlink, 42, true, false, 0),
        ] {
            let mut m = messages(42);
            let s = Status {
                decision: Decision {
                    source,
                    phase: Phase::Active,
                    loss_latched: false,
                    reset_required: false,
                },
                handoff_mono_time: 0,
                delay_mono_time: 0,
                generation: "test".into(),
                frame,
                execution_ms: 35.,
                validated,
                link_warning: None,
                lane_audit: Some([2.; 7]),
            };
            publication(&mut m, &s, fresh, None, false).unwrap();
            let event::ModelV2(model) = m
                .model
                .get_root_as_reader::<event::Reader>()
                .unwrap()
                .which()
                .unwrap()
            else {
                panic!()
            };
            let event::DrivingModelData(d) = m
                .driving
                .get_root_as_reader::<event::Reader>()
                .unwrap()
                .which()
                .unwrap()
            else {
                panic!()
            };
            assert_eq!(
                model
                    .unwrap()
                    .get_jetlink()
                    .unwrap()
                    .get_t6w5_lane_logits()
                    .unwrap()
                    .len(),
                expected
            );
            assert_eq!(
                d.unwrap()
                    .get_jetlink()
                    .unwrap()
                    .get_t6w5_lane_logits()
                    .unwrap()
                    .len(),
                0
            );
        }
    }
}
