use crate::{process, standby, Options};
use openpilot_cereal::{car_capnp::car_params, custom_capnp::carrot_man, log_capnp::event};
use openpilot_desire::{command::CommandReader, helper::DesireHelper};
use openpilot_driving_modeld::{
    bus::{self, Inputs},
    diagnostics::{thread_cpu, FrameTiming},
    indicator, internal_model, jetlink, noo, noo_aux, parameters,
    publication::{Output, Publication, Sources},
    state::State,
    usb_selection, Error,
};
use openpilot_jetlink::{
    jetson_pick::T6W5_SHA,
    runtime::{FRAME_BUDGET_NS, WARM_FRAME},
    transition::{Phase, Source},
};
use openpilot_logging::{
    log_site,
    producer::Logger,
    record::{Level, Record},
    runtime::RuntimeDiagnostics,
};
use openpilot_messaging::{
    runtime::{PubMaster, SubMaster},
    state::Options as SubscriberOptions,
};
use openpilot_model_runtime::catalog::Catalog;
use openpilot_modeld::{
    calibration::DrivingCalibration, camera::receive_pair_traced, inputs::DropTracker,
    model_wire::ModelTiming,
};
use std::{
    env,
    io::Cursor,
    path::Path,
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc,
    },
    time::{Duration, Instant},
};

pub struct Configuration {
    pub options: Options,
    pub usb: usb_selection::Configuration,
}

pub fn run(
    config: Configuration,
    logger: &mut Logger,
    stop: &Arc<AtomicBool>,
) -> Result<(), Error> {
    let Configuration {
        options,
        usb: usb_config,
    } = config;
    let params = parameters::open()?;
    let standby_requested = params.get_bool("JetlinkHotStandby").unwrap_or(false);
    let catalog = Catalog::load(&options.catalog)?;
    let Some((mut main, mut extra, main_wide)) =
        process::cameras(stop, parameters::use_wide(&params)?, logger)?
    else {
        return Ok(());
    };
    let layout = main
        .client
        .layout()
        .ok_or(Error::Contract("connected camera has no layout"))?;
    // InternalDrivingModel selects a model from internal_model::MODELS; each
    // non-CD210 model is a catalog next to CD210's. Any failure to load it
    // keeps driving on CD210, and the screen badge and Carrot Web show it
    // through InternalDrivingModelStatus.
    let wanted =
        internal_model::selected(parameters::integer(&params, "InternalDrivingModel").unwrap_or(0));
    let mut selection_error = None;
    let alternative = (|| -> Result<_, Error> {
        if wanted == &internal_model::CD210 {
            return Ok(None);
        }
        let path = options.catalog.with_file_name(wanted.directory);
        let catalog = if wanted == &internal_model::SCARAB {
            Catalog::load_scarab(&path)?
        } else {
            Catalog::load(&path)?
        };
        Ok(Some(catalog))
    })()
    .map_err(|error| selection_error = Some(format!("model files: {error}")))
    .ok()
    .flatten();
    let mut runtime = match alternative
        .as_ref()
        .map(|alternative| process::model(alternative, &layout, logger))
    {
        Some(Ok(runtime)) => runtime,
        Some(Err(error)) => {
            selection_error = Some(format!("load: {error}"));
            process::model(&catalog, &layout, logger)?
        }
        None => process::model(&catalog, &layout, logger)?,
    };
    let standby_configured = standby_requested && runtime.supports_jetlink_standby();
    let _ = logger.emit(
        log_site!(),
        Record::text(
            Level::Info,
            format!(
                "Jetlink hot standby requested={standby_requested} available={standby_configured}"
            ),
        ),
    );
    if let Some(error) = &selection_error {
        logger.emit(
            log_site!(),
            Record::text(
                Level::Error,
                format!("{} unavailable, using CD210: {error}", wanted.name),
            ),
        )?;
    }
    params.put(
        "InternalDrivingModelStatus",
        serde_json::json!({
            "selected": wanted.id,
            "running": runtime.model_id(),
            "error": selection_error,
        })
        .to_string()
        .as_bytes(),
    )?;
    let camera = [
        u32::try_from(layout.width).map_err(|_| Error::Contract("camera width"))?,
        u32::try_from(layout.height).map_err(|_| Error::Contract("camera height"))?,
    ];
    let usb_discovery = usb_selection::monitor(usb_config, params.clone(), camera)
        .map_err(|error| eprintln!("eGPU discovery unavailable: {error}"))
        .ok();
    let mut recovery = None;
    let mut usb_first_publication = false;
    let mut subscribers = SubMaster::for_runtime(bus::TOPICS, SubscriberOptions::default())?;
    let mut publishers = PubMaster::for_runtime(bus::OUTPUTS)?;
    let Some(car_params) = process::car_params(&params, stop)? else {
        return Ok(());
    };
    let car_params = capnp::serialize::read_message(
        Cursor::new(car_params),
        capnp::message::ReaderOptions::new(),
    )?;
    let longitudinal_delay = f64::from(
        car_params
            .get_root::<car_params::Reader>()?
            .get_longitudinal_actuator_delay(),
    );
    logger.emit(
        log_site!(),
        Record::text(
            Level::Info,
            format!(
                "modeld got CarParams: {}",
                car_params
                    .get_root::<car_params::Reader>()?
                    .get_brand()?
                    .to_str()?
            ),
        ),
    )?;
    let mut state = State::new(
        longitudinal_delay,
        parameters::float(&params, "VEgoStopping")? * 0.01,
        parameters::float(&params, "CameraYawTrimDeg")? * 0.01,
    );
    let mut calibration = DrivingCalibration::default();
    let mut drops = DropTracker::default();
    let fingerprint = car_params
        .get_root::<car_params::Reader>()?
        .get_car_fingerprint()?
        .to_str()?
        .to_owned();
    let support = indicator::Support::read(car_params.get_root::<car_params::Reader>()?)?;
    let supported = support.any();
    let (tesla_signals, native_voice) = {
        let cp = car_params.get_root::<car_params::Reader>()?;
        let brand = cp.get_brand()?.to_str()?;
        let flags = cp.get_flags();
        // carrot voice_indicator.native_indicator: EA_02 or Hyundai SPAS2.
        const HYUNDAI_NATIVE: u32 = (1 << 13) | 1 | (1 << 5); // CANFD | CANFD_HDA2 | ENABLE_BLINKERS
                                                              // carrot 2accb1fa3: a Kick car has no native voice route.
        let native = !cp.get_passive()
            && !support.kick
            && !support.kick_no_lever
            && ((brand == "volkswagen" && flags & 16384 != 0)
                || (brand == "hyundai" && flags & HYUNDAI_NATIVE == HYUNDAI_NATIVE));
        (brand == "tesla" && flags & 32 != 0, native) // TeslaFlags.AUTO_TURN_SIGNALS
    };
    let mut publication = Publication::new(
        DesireHelper::new(
            supported,
            if supported {
                indicator::startup_journal()
            } else {
                None
            },
        )
        .with_kick(support.kick)
        .with_tesla(tesla_signals, (process::monotonic() * 1e9) as u64)
        .with_assistant(&fingerprint, native_voice),
    );
    let mut commands = CommandReader::new(
        Path::new("/dev/shm/carrot-bluetooth"),
        "lane",
        process::monotonic(),
    );
    let raw = env::var_os("SEND_RAW_PRED").is_some_and(|value| !value.is_empty());
    let simulation = env::var("SIMULATION")
        .unwrap_or_else(|_| "0".to_owned())
        .trim()
        .parse::<i64>()
        .map_err(|_| Error::Contract("invalid SIMULATION"))?
        != 0;
    let mut navigation_input = openpilot_driving_modeld::navigation::NavigationInput::default();
    let mut external =
        openpilot_jetlink::runtime::Runtime::new(Path::new("/dev/shm/carrot-jetlink.sock"))?;
    let mut external_stored = None;
    let mut external_display = jetlink::ModelStatusWriter::new(std::path::Path::new(
        openpilot_jetlink::status::MODEL_STATUS,
    ));
    let mut frame_count = 0u64;
    let mut noo_aux_filter = noo_aux::Filter::default();
    // Set while frames are answered by the peer model only.
    let mut internal_stale = false;
    let mut standby = standby::Standby::default();
    let mut standby_logged: Option<(&'static str, Instant)> = None;
    let mut last_valid_frame = None;
    let mut camera_gap = openpilot_driving_modeld::camera_gap::CameraGapTrace::default();
    let mut diagnostics = RuntimeDiagnostics::new("modeld", 1.0);
    // Reuse an empty instruction after carrotMan stops publishing.
    let mut empty = capnp::message::Builder::new_default();
    empty.init_root::<carrot_man::Builder>();
    let idle_navigation = empty.get_root_as_reader::<carrot_man::Reader>()?;
    while !stop.load(Ordering::Relaxed) {
        if let Some(candidate) = usb_discovery.as_ref().and_then(|rx| rx.try_recv().ok()) {
            recovery = Some(candidate);
        }
        let loop_start = process::monotonic();
        let cpu_start = thread_cpu();
        if state.begin_iteration() {
            state.refresh(parameters::settings(&params)?);
        }
        camera_gap.received.clear();
        let Some(pair) =
            receive_pair_traced(&mut main, extra.as_mut(), Some(&mut camera_gap.received))?
        else {
            standby.reset_history();
            logger.emit(
                log_site!(),
                Record::text(
                    Level::Debug,
                    "camera pair unavailable or out of sync".into(),
                ),
            )?;
            continue;
        };
        let camera_ready = process::monotonic();
        let camera_arrival = Instant::now();
        let frame = pair.main();
        let extra_frame = pair.extra();
        runtime.validate_frame(&frame.buffer.layout)?;
        runtime.validate_frame(&extra_frame.buffer.layout)?;
        subscribers.update(Duration::ZERO)?;
        let sources = Inputs::read(&subscribers.state)?;
        sources.update_calibration(
            &subscribers.state,
            &mut calibration,
            state.settings.camera_yaw_trim,
            main_wide,
            extra.is_some(),
        )?;
        let dropped = drops.observe(frame.metadata.frame_id);
        if dropped.prepare_only {
            logger.emit(
                log_site!(),
                Record::text(
                    Level::Error,
                    format!(
                        "camera dropped {} frames; advancing model history",
                        dropped.dropped
                    ),
                ),
            )?;
        }
        let (lateral, longitudinal) = state.action_times();
        let model_controls = openpilot_driving_modeld::usb_model::Controls {
            desire: i32::from(publication.desire.model_desire()),
            is_rhd: sources.monitoring.get_is_r_h_d(),
            lateral_time: lateral,
            longitudinal_time: longitudinal,
            speed: f64::from(sources.car.get_v_ego()),
        };
        runtime.update_inputs(model_controls);
        let start = Instant::now();
        let inference_started = process::monotonic();
        let camera_age_at_run_ms =
            (process::monotonic() - frame.metadata.timestamp_eof as f64 * 1e-9) * 1000.0;
        let inference_cpu_start = thread_cpu();
        let join_now = process::monotonic();
        let mut join_valid = [false; 3];
        let mut join_received = [0.; 3];
        for (index, name) in ["carState", "selfdriveState", "carControl"]
            .into_iter()
            .enumerate()
        {
            let topic = subscribers.state.topic(name)?;
            join_valid[index] = topic.valid && topic.alive;
            join_received[index] = topic.receive_time;
        }
        let controls = openpilot_jetlink::transition::ControlState {
            join_allowed: openpilot_driving_modeld::recovery::may_join(
                join_now,
                join_valid,
                join_received,
                sources.car.get_standstill(),
                f64::from(sources.car.get_v_ego()),
                sources.car.get_steering_pressed(),
            ),
            warm_join: openpilot_driving_modeld::recovery::may_join_warm(
                state.settings.jetlink_join_driving,
                join_now,
                join_valid,
                join_received,
                f64::from(sources.car.get_v_ego()),
                f64::from(sources.car.get_steering_angle_deg()),
                sources.car.get_left_blinker() || sources.car.get_right_blinker(),
                publication.desire.desire,
            ),
        };
        let mut desire = [0.0; 8];
        let desire_index = usize::from(u16::from(publication.desire.model_desire()));
        if let Some(value) = desire.get_mut(desire_index) {
            *value = 1.0;
        }
        let traffic = if sources.monitoring.get_is_r_h_d() {
            [0.0, 1.0]
        } else {
            [1.0, 0.0]
        };
        let usb_navigation = runtime.usb_navigation_model();
        // NOO input v0: built at 5 Hz for the log, every frame for NavModelCommand 2.
        let v_ego = f64::from(sources.car.get_v_ego());
        let noo_now = process::monotonic();
        let rpy = sources
            .calibration
            .get_rpy_calib()
            .ok()
            .filter(|rpy| rpy.len() == 3)
            .map(|rpy| [rpy.get(0), rpy.get(1), rpy.get(2)].map(f64::from));
        let noo_log = frame_count.is_multiple_of(4);
        let navi_only = || noo::Inputs {
            navi: noo::read_navi(&subscribers.state, noo_now).unwrap_or(None),
            recog: None,
        };
        let noo_inputs = if noo_log {
            Some(noo::read(&subscribers.state, rpy, v_ego, noo_now))
        } else {
            (navigation_input.mode() == 2).then(navi_only)
        };
        let noo_vector = noo_inputs.as_ref().map(noo::vector);
        if let Some(inputs) = noo_inputs.as_ref() {
            noo_aux_filter.set_turn(noo_aux::turn(inputs), noo_now);
            let lanes = inputs.navi.as_ref().and_then(|n| n.lanes.as_ref());
            noo_aux_filter
                .set_map_lanes(lanes.map_or(0, |l| l.count), lanes.map_or(0, |l| l.current));
        }
        let navigation = navigation_input
            .update(
                usb_navigation.is_some() || external.navigation_model(),
                v_ego,
                || match noo_vector {
                    Some(vector) => noo::without_recognizer(vector),
                    // The mode can change in update() on the same frame.
                    None => noo::model_vector(&navi_only()),
                },
            )
            .unwrap_or([0.; openpilot_modeld::navigation::NAVIGATION_LEN]);
        if let (true, Some(inputs), Some(vector)) =
            (noo_log, noo_inputs.as_ref(), noo_vector.as_ref())
        {
            if inputs.navi.is_some() || inputs.recog.is_some() {
                publishers.send(
                    "nooInput",
                    &noo::message(
                        vector,
                        inputs,
                        (noo_now * 1e9) as u64,
                        navigation_input.mode(),
                    )?,
                )?;
            }
        }
        if let Some(model) = usb_navigation {
            model.set_navigation(&navigation)?;
        }
        let primary_before_begin = external.status.decision.source == Source::Jetlink;
        let standby_session = standby_configured
            && !standby.suspended
            && !runtime.uses_usb()
            && external.selected_sha() == T6W5_SHA;
        let standby_frame = standby::Frame {
            main: frame.metadata,
            extra: extra_frame.metadata,
            orientation: rpy.unwrap_or([f64::NAN; 3]),
            yaw_trim: state.settings.camera_yaw_trim,
        };
        let mut standby_reason = if standby_session {
            standby
                .begin_frame(
                    standby_frame,
                    // Spectra's VisionIPC SOF/EOF are in CLOCK_BOOTTIME.
                    noo_aux::boot_ns(),
                    dropped.prepare_only,
                    calibration.seen()
                        && subscribers.state.topic("liveCalibration")?.fresh(join_now, 2.)
                        && matches!(
                            sources.calibration.get_cal_status(),
                            Ok(openpilot_cereal::log_capnp::live_calibration_data::Status::Calibrated)
                        ),
                )
                .err()
        } else {
            standby.reset_history();
            Some("not_in_t6w5_session")
        };
        let mut shared_warp = false;
        external.begin(
            openpilot_jetlink::runtime::FrameInput {
                controls,
                frame: frame.metadata.frame_id,
                source_sof: frame.metadata.timestamp_sof,
                prepare_only: dropped.prepare_only,
                camera_ready: calibration.seen() && !runtime.uses_usb(),
                desire,
                traffic,
                action: [lateral as f32, longitudinal as f32],
                navigation,
                navigation_mode: navigation_input.mode(),
            },
            || {
                let warped = runtime
                    .warp_for_jetlink(
                        &frame.buffer,
                        &extra_frame.buffer,
                        [calibration.main(), calibration.extra()],
                    )
                    .map_err(|error| openpilot_jetlink::Error::Native(error.to_string()));
                shared_warp = standby_session && warped.is_ok();
                warped
            },
        );
        jetlink::persist(&params, &mut external_stored, &external.status)?;
        let external_frame = external.awaiting_frame() && !runtime.uses_usb();
        let standby_session = standby_session && external.selected_sha() == T6W5_SHA;
        let failed_at_begin = standby_session
            && external.status.decision.phase == Phase::Lost
            && (primary_before_begin
                || external.status.link_warning.is_some_and(|warning| {
                    warning.kind == "unstable" && warning.frame_id == frame.metadata.frame_id
                }));
        let standby_primary = standby_session && (external_frame || failed_at_begin);
        let mut standby_prediction = None;
        let mut attempted_policy = false;
        let mut clean_without_policy = false;
        let mut policy_cost = Duration::ZERO;
        let controls_finite = [v_ego, lateral, longitudinal]
            .into_iter()
            .all(|value| (value as f32).is_finite());
        let controls_allow_standby = |reserve: Duration| {
            let now = process::monotonic();
            standby::controls_fresh(now, join_valid, join_received, reserve)
                && sources.control.get_enabled()
                && sources.control.get_lat_active()
                && !sources.car.get_steering_pressed()
                && !sources.car.get_brake_pressed()
                && !sources.car.get_gas_pressed()
        };
        let prediction = if external_frame || failed_at_begin {
            // The RPC worker can wait on Jetson while CD210 uses the same
            // warped pair on the local GPU. Only this branch runs extra work.
            if standby_primary && standby_reason.is_none() {
                if !shared_warp {
                    standby_reason = Some("shared_warp_unavailable");
                } else if !controls_finite {
                    standby_reason = Some("nonfinite_inputs");
                } else if !standby.room_for_policy(camera_arrival.elapsed()) {
                    standby.record_cost(camera_arrival.elapsed(), None);
                    standby_reason = Some("frame_work_budget");
                } else if !standby_frame.fresh(noo_aux::boot_ns()) {
                    standby_reason = Some("camera_age");
                } else if internal_stale
                    && runtime.restart_prepared_standby(model_controls).is_err()
                {
                    standby.suspended = true;
                    standby_reason = Some("internal_reset");
                } else if !standby.room_for_policy(camera_arrival.elapsed()) {
                    // The queues are clean. Do not rewrite them again while waiting
                    // for a frame with enough time for the policy.
                    clean_without_policy = true;
                    standby.record_cost(camera_arrival.elapsed(), None);
                    standby_reason = Some("reset_work_budget");
                } else {
                    attempted_policy = true;
                    let policy_started = Instant::now();
                    let candidate = runtime.infer_prepared_jetlink(false, true);
                    policy_cost = policy_started.elapsed();
                    let on_time = standby.record_cost(camera_arrival.elapsed(), Some(policy_cost));
                    match candidate {
                        Ok(Some(candidate)) => {
                            standby_prediction = Some(candidate);
                            if !on_time || !standby_frame.fresh(noo_aux::boot_ns()) {
                                standby_reason = Some("frame_work_budget");
                            }
                        }
                        Ok(None) | Err(_) => standby_reason = Some("internal_policy"),
                    }
                }
            }
            internal_stale = standby_prediction.is_none() && !clean_without_policy;
            Ok(None)
        } else {
            if internal_stale {
                runtime.reset_internal()?;
                runtime.update_inputs(model_controls);
                internal_stale = false;
                shared_warp = false;
            }
            if standby_session && shared_warp {
                runtime.infer_prepared_jetlink(dropped.prepare_only, false)
            } else {
                runtime.infer(
                    &frame.buffer,
                    &extra_frame.buffer,
                    [calibration.main(), calibration.extra()],
                    dropped.prepare_only,
                )
            }
        };
        let prediction = match prediction {
            Ok(prediction) => prediction,
            Err(error) if runtime.uses_usb() => {
                logger.emit(
                    log_site!(),
                    Record::text(
                        Level::Error,
                        format!("eGPU model failed, falling back to internal GPU: {error}"),
                    ),
                )?;
                if let Some(active_recovery) = &mut recovery {
                    if let Err(arm_error) =
                        active_recovery.failed(process::monotonic(), &error.to_string())
                    {
                        eprintln!("eGPU recovery could not be armed: {arm_error}");
                        recovery = None;
                    }
                }
                usb_selection::fail(&params)?;
                runtime.disable_usb();
                runtime.reset_internal_after_usb()?;
                drops.reset_warmup();
                // A failed USB wait can outlive this camera pair. The consumed
                // frame is already accounted for by DropTracker; receive a fresh
                // synchronized pair before native inference or publication.
                continue;
            }
            Err(error) => return Err(error),
        };
        let native_output_finite = prediction
            .as_ref()
            .is_some_and(|_| standby_session && runtime.internal_output_is_finite());
        if standby_session && prediction.is_some() && !native_output_finite {
            internal_stale = true;
        }
        if standby_session && standby_reason.is_none() {
            standby_reason = match standby_prediction.as_ref().or(prediction.as_ref()) {
                Some(candidate)
                    if controls_finite
                        && (attempted_policy || native_output_finite)
                        && standby_frame.fresh(noo_aux::boot_ns()) =>
                {
                    let action = state.preview_action(candidate, v_ego);
                    standby.observe_prediction(action, v_ego).err().or_else(|| {
                        if !standby_primary {
                            return None;
                        }
                        if !controls_allow_standby(WARM_FRAME) {
                            Some("controls_or_driver_override")
                        } else if last_valid_frame != Some(frame.metadata.frame_id.wrapping_sub(1))
                            || !standby::actions_close(state.previous_action, action, v_ego)
                        {
                            Some("previous_published_action")
                        } else {
                            None
                        }
                    })
                }
                _ => {
                    standby.reset_history();
                    Some("missing_or_invalid_internal_output")
                }
            };
        } else if standby_primary {
            standby.reset_history();
        }
        let fast_candidate = standby_primary
            && standby_reason.is_none()
            && policy_cost < WARM_FRAME
            && camera_arrival.elapsed() < WARM_FRAME
            && standby_frame.fresh(noo_aux::boot_ns());
        let mut prediction = match standby_prediction.filter(|_| fast_candidate) {
            Some(native) if external_frame => external.finish_with_standby(native),
            Some(native) => external.finish(Some(native)),
            None => external.finish(prediction),
        };
        let standby_handoff = fast_candidate
            && external.status.decision.source == Source::Native
            && prediction.is_some();
        let before_deadline = || {
            start.elapsed() < Duration::from_nanos(FRAME_BUDGET_NS)
                && standby_frame.fresh(noo_aux::boot_ns())
        };
        let primary_loss = external_frame || failed_at_begin;
        let fresh_fallback = !standby_primary || before_deadline();
        if primary_loss && prediction.is_none() && !attempted_policy && fresh_fallback {
            // "Jetlink failed; restoring local model": the peer's frame was
            // lost (the fault file already asks for disengagement), so this
            // frame is answered by the internal model from a cleared history.
            runtime.reset_internal()?;
            runtime.update_inputs(model_controls);
            internal_stale = false;
            prediction = runtime.infer(
                &frame.buffer,
                &extra_frame.buffer,
                [calibration.main(), calibration.extra()],
                dropped.prepare_only,
            )?;
            if prediction.is_some() {
                external.count_native_output();
            }
        }
        if primary_loss && prediction.is_none() {
            standby.reset_history();
            internal_stale |= standby_primary;
        }
        jetlink::persist(&params, &mut external_stored, &external.status)?;
        external_display.update_selected(
            &external.status,
            &external.detail,
            openpilot_jetlink::now_ns() as f64 / 1e9,
            external.selected_sha(),
        )?;
        // A fast handoff or cold recovery in this mode is also bounded by
        // both capture timestamps, even when Jetlink is no longer the source.
        let bounded_fallback = standby_primary && external.status.decision.source == Source::Native;
        let standby_publishable = || !standby_handoff || controls_allow_standby(Duration::ZERO);
        if (bounded_fallback && !before_deadline()) || !standby_publishable() {
            prediction = None;
            standby.reset_history();
            internal_stale = true;
        }
        let model_execution_time = start.elapsed().as_secs_f64();
        let inference_finished = process::monotonic();
        let inference_cpu_ms = (thread_cpu() - inference_cpu_start) * 1000.0;
        let published = prediction.is_some();
        let mut model_valid = false;
        if let Some(prediction) = prediction {
            // Use the current lines for desire, but commit the filter only once
            // this frame has passed the same publication deadline as modelV2.
            let mut noo_line_block = [false; 2];
            let pending_aux = prediction.noo_aux.as_ref().map(|aux| {
                let aux_now = process::monotonic();
                let mut next = noo_aux_filter.clone();
                let out = next.update(aux, v_ego, aux_now);
                noo_line_block = out.line_block;
                (aux, next, out, (aux_now * 1e9) as u64, noo_aux::boot_ns())
            });
            let config = if (publication.desire.frame + 1).is_multiple_of(100) {
                Some(parameters::desire_config(&params)?)
            } else {
                None
            };
            let now = process::timestamp()?;
            let desire_now = now as f64 * 1e-9;
            let navigation = if subscribers.state.topic("carrotMan")?.fresh(desire_now, 1.) {
                sources.navigation
            } else {
                idle_navigation
            };
            let previous_action = state.previous_action;
            let mut messages = publication.build(
                &mut state,
                Output {
                    prediction: &prediction,
                    timing: ModelTiming {
                        log_mono_time: now,
                        frame_id: frame.metadata.frame_id,
                        frame_id_extra: extra_frame.metadata.frame_id,
                        camera_state_frame_id: sources.road.get_frame_id(),
                        frame_drop: dropped.ratio,
                        timestamp_eof: frame.metadata.timestamp_eof,
                        model_execution_time,
                        valid: calibration.seen(),
                    },
                    simulation,
                    dropped: dropped.dropped,
                    raw_predictions: jetlink::raw_predictions(
                        raw,
                        external.status.decision.source,
                        runtime.raw_predictions(),
                    )?,
                },
                Sources {
                    car: sources.car,
                    navigation,
                    lane: bus::nav_lane(&subscribers.state).unwrap_or(None),
                    // 12-09 drive (00000d14): the aux head's stop line jumped 8-24 m and
                    // held left turns past TMAP's point, and its lines held right turns
                    // to the end; turn timing is the recognizer's line and TMAP again.
                    stop_line: bus::stop_line(&subscribers.state, rpy, v_ego, desire_now),
                    radar: sources.radar,
                    noo_line_block,
                    // Off since the 12-09 drive (see stop_line above); logged in nooAux.
                    noo_turn_lines: None,
                    lateral_active: sources.control.get_lat_active(),
                    live_lateral_delay: sources.delay.get_lateral_delay().into(),
                    indicator: indicator::inputs(
                        &subscribers.state,
                        sources.control,
                        &params,
                        &publication.desire,
                        support.kick_no_lever,
                        desire_now,
                    )?,
                    alc_block: bus::ccnc_alc_block(&subscribers.state, now)
                        .unwrap_or([openpilot_desire::types::RemoteLaneBlock::None; 2]),
                },
                || config.clone().unwrap_or_default(),
                |allowed| commands.read(allowed, process::monotonic()),
            )?;
            model_valid = messages
                .model
                .get_root_as_reader::<event::Reader>()?
                .get_valid();
            let mut fresh = true;
            if let Some((aux, next, mut out, mono_ns, boot_ns)) = pending_aux {
                fresh = external.valid_at_publish()
                    && (!bounded_fallback || before_deadline())
                    && standby_publishable();
                out.valid &= model_valid && fresh;
                if out.valid {
                    noo_aux_filter = next;
                }
                publishers.send(
                    "nooAux",
                    &noo_aux::message(aux, &out, frame.metadata.frame_id, mono_ns, boot_ns)?,
                )?;
            }
            fresh = fresh && external.valid_at_publish();
            jetlink::persist(&params, &mut external_stored, &external.status)?;
            fresh = fresh && (!bounded_fallback || before_deadline()) && standby_publishable();
            // A Jetlink frame may expire while publication is built.
            model_valid &= fresh;
            if model_valid {
                noo_aux_filter.lane_change(
                    match publication.desire.lane_change_state {
                        openpilot_desire::types::State::Off => 0,
                        openpilot_desire::types::State::PreLaneChange => 1,
                        openpilot_desire::types::State::Starting => 2,
                        openpilot_desire::types::State::Finishing => 3,
                    },
                    publication.desire.lane_change_direction,
                );
            } else {
                // Never smooth the next action against a rejected model frame.
                state.previous_action = previous_action;
            }
            let native_standby =
                (standby_handoff && model_valid).then_some(frame.metadata.frame_id);
            let standby_guard = standby_configured && external.selected_sha() == T6W5_SHA;
            jetlink::publication(
                &mut messages,
                &external.status,
                fresh,
                native_standby,
                standby_guard,
            )?;
            publishers.send(
                "modelV2",
                &capnp::serialize::write_message_to_words(&messages.model),
            )?;
            publishers.send(
                "drivingModelData",
                &capnp::serialize::write_message_to_words(&messages.driving),
            )?;
            publishers.send(
                "cameraOdometry",
                &capnp::serialize::write_message_to_words(&messages.pose),
            )?;
            if usb_first_publication && runtime.uses_usb() {
                usb_selection::published(&params)?;
                usb_first_publication = false;
            }
        }
        if model_valid {
            last_valid_frame = Some(frame.metadata.frame_id);
        } else if standby_handoff {
            standby.reset_history();
            internal_stale = true;
        }
        if standby_configured && (standby_session || standby.suspended || standby_logged.is_some())
        {
            let reason = if standby_handoff {
                if model_valid {
                    "handoff"
                } else {
                    "handoff_rejected"
                }
            } else if standby.suspended {
                "suspended_over_budget"
            } else if standby_primary && fast_candidate {
                "ready"
            } else if standby_primary && standby_reason.is_none() {
                "frame_work_budget"
            } else {
                standby_reason.unwrap_or("native_history_ready")
            };
            let last_log = standby_logged;
            if standby_handoff
                || last_log.is_none_or(|(last, at)| {
                    last != reason && (standby.suspended || at.elapsed() >= Duration::from_secs(1))
                })
            {
                standby_logged = Some((reason, Instant::now()));
                let _ = logger.emit(
                    log_site!(),
                    Record::text(Level::Info, format!(
                        "Jetlink hot standby {reason} phase={:?} frame={} policy_ms={:.1} frame_work_ms={:.1}",
                        external.status.decision.phase,
                        frame.metadata.frame_id,
                        policy_cost.as_secs_f64() * 1000.,
                        model_execution_time * 1000.,
                    )),
                );
            }
        }
        if !runtime.uses_usb() {
            if let Some(active_recovery) = &mut recovery {
                let now = process::monotonic();
                let camera_age = now - frame.metadata.timestamp_eof as f64 * 1e-9;
                let healthy = model_valid && !external_frame && (0. ..0.15).contains(&camera_age);
                let join_topics = ["carState", "selfdriveState", "carControl"];
                let mut valid = [false; 3];
                let mut received = [0.; 3];
                for (index, name) in join_topics.into_iter().enumerate() {
                    let topic = subscribers.state.topic(name)?;
                    valid[index] = topic.valid && topic.alive;
                    received[index] = topic.receive_time;
                }
                let join = openpilot_driving_modeld::recovery::may_join(
                    now,
                    valid,
                    received,
                    sources.car.get_standstill(),
                    f64::from(sources.car.get_v_ego()),
                    sources.car.get_steering_pressed(),
                );
                let join = join
                    && !external_frame
                    && !sources.control.get_lat_active()
                    && !sources.control.get_long_active();
                let previous = active_recovery.policy.state;
                let recovered = active_recovery
                    .observe(now, healthy, now - camera_ready, dropped.dropped > 0)
                    .and_then(|()| {
                        active_recovery.tick(
                            now,
                            params.get_bool("UsbGpuPresent")?
                                && params.get_bool("UsbGpuCompiled")?,
                            join,
                        )
                    });
                match recovered {
                    Ok(Some(model)) => {
                        runtime.enable_usb(model);
                        usb_first_publication = true;
                        params.put_bool("UsbGpuStartupFailed", false)?;
                        params.put_bool("UsbGpuLoading", true)?;
                        drops.reset_warmup();
                    }
                    Ok(None) if previous != active_recovery.policy.state => {
                        use openpilot_driving_modeld::recovery_policy::State;
                        match active_recovery.policy.state {
                            State::Recovering | State::Ready => {
                                params.put_bool("UsbGpuLoading", true)?
                            }
                            State::Stopped => usb_selection::fail(&params)?,
                            _ => params.put_bool("UsbGpuLoading", false)?,
                        }
                    }
                    Ok(None) => {}
                    Err(error) => {
                        usb_selection::fail(&params)?;
                        eprintln!("eGPU recovery disabled; retaining internal model: {error}");
                        recovery = None;
                    }
                }
            }
        }
        {
            let now = process::monotonic();
            let backend = if external.status.decision.source
                == openpilot_jetlink::transition::Source::Jetlink
            {
                "jetlink"
            } else if runtime.uses_usb() {
                "usbgpu"
            } else {
                "internal"
            };
            camera_gap.record(
                logger,
                now,
                frame.metadata.frame_id,
                dropped.dropped,
                backend,
                &[
                    ("camera_wait", (camera_ready - loop_start) * 1000.0),
                    (
                        "before_inference",
                        (inference_started - camera_ready) * 1000.0,
                    ),
                    ("inference", model_execution_time * 1000.0),
                    ("postprocess", (now - inference_finished) * 1000.0),
                    ("loop", (now - loop_start) * 1000.0),
                ],
            );
        }
        FrameTiming {
            frame_id: frame.metadata.frame_id,
            loop_start,
            cpu_start,
            camera_ready,
            camera_age_at_run_ms,
            inference_seconds: model_execution_time,
            inference_cpu_ms,
            inference_finished,
            postprocess_end: process::monotonic(),
            loop_end: process::monotonic(),
            cpu_end: thread_cpu(),
            dropped: dropped.dropped,
            published,
            jetlink: external.frame_stages_ms(),
        }
        .record(&mut diagnostics, logger);
        frame_count += 1;
        if options.frames == Some(frame_count) {
            break;
        }
    }
    Ok(())
}
