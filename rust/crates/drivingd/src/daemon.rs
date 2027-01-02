use crate::{process, Options};
use openpilot_cereal::{car_capnp::car_params, log_capnp::event};
use openpilot_desire::{command::CommandReader, helper::DesireHelper};
use openpilot_driving_modeld::{
    bus::{self, Inputs},
    diagnostics::{thread_cpu, FrameTiming},
    indicator, jetlink, noo, noo_aux, parallax, parameters,
    publication::{Output, Publication, Sources},
    state::State,
    usb_selection, Error,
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
    let (wanted, mut selection_error) = openpilot_driving_modeld::internal_model::of_this_drive(
        parameters::integer(&params, "InternalDrivingModel").unwrap_or(0),
        params.get("InternalDrivingModelStatus")?.as_deref(),
    );
    let cd210 = &openpilot_driving_modeld::internal_model::CD210;
    let alternative = if wanted == cd210 || selection_error.is_some() {
        None
    } else {
        let path = options.catalog.with_file_name(wanted.directory);
        Catalog::load(&path)
            .map_err(|error| selection_error = Some(format!("model files: {error}")))
            .ok()
    };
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
    if let Some(error) = &selection_error {
        logger.emit(
            log_site!(),
            Record::text(
                Level::Error,
                format!("{} unavailable, using CD210: {error}", wanted.name),
            ),
        )?;
    }
    let status = usb_selection::Status::new(params.clone());
    status.put(
        "InternalDrivingModelStatus",
        serde_json::json!({
            "selected": wanted.id,
            "running": runtime.model_id(),
            "error": selection_error,
        })
        .to_string(),
    );
    let camera = [
        u32::try_from(layout.width).map_err(|_| Error::Contract("camera width"))?,
        u32::try_from(layout.height).map_err(|_| Error::Contract("camera height"))?,
    ];
    let usb_discovery = usb_selection::monitor(usb_config, params.clone(), status.clone(), camera)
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
        parameters::stopping_speed(&params)?,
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
        // Only the Kick variant with an independent, verified lever can
        // distinguish a driver press from its own lane-crossing lamp.
        .with_kick_stalk(support.kick)
        .with_tesla(tesla_signals, (process::monotonic() * 1e9) as u64)
        .with_assistant(&fingerprint, native_voice)
        // An unreadable value must not stop the start. The loop still ends at frame 100 on it.
        .with_config(parameters::desire_config(&params).unwrap_or_default()),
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
    let mut turn_guidance = openpilot_driving_modeld::navigation::TurnGuidance::default();
    let mut external =
        openpilot_jetlink::runtime::Runtime::new(Path::new("/dev/shm/carrot-jetlink.sock"))?;
    let mut parallax = parallax::Parallax::default();
    let mut external_display = jetlink::ModelStatusWriter::new(std::path::Path::new(
        openpilot_jetlink::status::MODEL_STATUS,
    ));
    let mut frame_count = 0u64;
    let mut noo_aux_filter = noo_aux::Filter::default();
    // Set while frames are answered by the peer model only.
    let mut internal_stale = false;
    let mut camera_gap = openpilot_driving_modeld::camera_gap::CameraGapTrace::default();
    let mut diagnostics = RuntimeDiagnostics::new("modeld", 1.0);
    let physical_turn_memory = fingerprint == "HYUNDAI_IONIQ_5_PE";
    let mut turn_intent = openpilot_driving_modeld::turn_intent::TurnIntentLog::for_car(
        &fingerprint,
        runtime.model_id(),
    );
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
            desire: i32::from(publication.desire.desire),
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
        let desire_index = usize::from(u16::from(publication.desire.desire));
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
                external.parallax_model().is_some(),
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
        let parallax_frame = parallax::Frame {
            state: &subscribers.state,
            car: sources.car,
            main: frame.metadata,
            extra: extra_frame.metadata,
            calibrated: extra.is_some() && calibration.calibrated() && !dropped.prepare_only,
        };
        let (wide, wide_rpy) = calibration.wide();
        let parallax_input = parallax.prepare(
            external.parallax_model().filter(|_| !runtime.uses_usb()),
            &params,
            &parallax_frame,
            (extra_frame.buffer.luma(), wide, wide_rpy),
            navigation_input.received_at(),
            inference_started,
        );
        let noo_map = parallax_input
            .noo
            .as_ref()
            .and_then(|noo| Some(noo.map.as_ref()?.route));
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
                parallax: parallax_input,
            },
            || {
                runtime
                    .warp_for_jetlink(
                        &frame.buffer,
                        &extra_frame.buffer,
                        [calibration.main(), calibration.extra()],
                    )
                    .map_err(|error| openpilot_jetlink::Error::Native(error.to_string()))
            },
        );
        // carrot's JoiningModel.run: a frame the peer model answers is not also
        // run on the internal model. The internal model's history goes stale
        // meanwhile and is cleared before its next run.
        let external_frame = external.awaiting_frame() && !runtime.uses_usb();
        let prediction = if external_frame {
            internal_stale = true;
            Ok(None)
        } else {
            if internal_stale {
                runtime.reset_internal()?;
                runtime.update_inputs(model_controls);
                internal_stale = false;
            }
            if physical_turn_memory {
                let now = process::monotonic();
                let age = now - frame.metadata.timestamp_eof as f64 * 1e-9;
                if let Some(fields) = runtime.prepare_turn_memory(
                    &sources,
                    &subscribers.state,
                    &publication.desire,
                    now,
                    !dropped.prepare_only,
                    calibration.seen() && (0.0..=0.25).contains(&age),
                )? {
                    if let Ok(record) = Record::event("turnMemory", Vec::new(), fields) {
                        let _ = logger.emit(log_site!(), record);
                    }
                }
            }
            runtime.infer(
                &frame.buffer,
                &extra_frame.buffer,
                [calibration.main(), calibration.extra()],
                dropped.prepare_only,
            )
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
                status.fail();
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
        let mut prediction = external.finish(prediction);
        if external_frame && prediction.is_none() {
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
        external_display.update_selected(
            &external.status,
            &external.detail,
            openpilot_jetlink::now_ns() as f64 / 1e9,
            external.selected_sha(),
        );
        let model_execution_time = start.elapsed().as_secs_f64();
        let inference_finished = process::monotonic();
        let inference_cpu_ms = (thread_cpu() - inference_cpu_start) * 1000.0;
        let published = prediction.is_some();
        let mut model_valid = false;
        if let Some(prediction) = prediction {
            let reply = external.take_parallax();
            let connected = external.parallax_model().is_some() && !runtime.uses_usb();
            let overlay = connected.then(|| {
                parallax.overlay(
                    &params,
                    &parallax_frame,
                    reply,
                    &prediction,
                    publication.desire.lane_change_state != openpilot_desire::types::State::Off,
                    [inference_started, process::monotonic()],
                )
            });
            let turns = turn_guidance.update(
                connected
                    && external.parallax_model()
                        == Some(openpilot_jetlink::parallax::Profile::NooV8),
                noo_map,
            );
            let turn_navigation = turns
                .filter(|_| {
                    overlay.as_ref().is_some_and(parallax::Overlay::has_noo)
                        && sources.navigation.get_external_route_active()
                })
                .map(|turns| openpilot_desire::types::TurnNavigation {
                    driver: sources.car.get_steering_pressed() || sources.car.get_brake_pressed(),
                    ..turns
                });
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
            let previous_action = state.previous_action;
            publication.desire.asked_once =
                !physical_turn_memory || external_frame || !runtime.keeps_requests();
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
                    ),
                    parallax: overlay.as_ref(),
                },
                Sources {
                    car: sources.car,
                    // The last one however old: `Indicator::navigation_stale`.
                    navigation: sources.navigation,
                    radar: sources.radar,
                    radar_fresh: indicator::fresh(
                        &subscribers.state,
                        "radarState",
                        process::monotonic(),
                        0.35,
                    )?,
                    tracks: subscribers
                        .state
                        .topic("liveTracks")
                        .is_ok_and(|topic| topic.updated && topic.valid)
                        .then_some(sources.tracks),
                    noo_line_block,
                    lateral_active: sources.control.get_lat_active(),
                    // The centre line limit is measured on this car only.
                    yaw_rate: if physical_turn_memory {
                        indicator::yaw_rate(&subscribers.state, process::monotonic())?
                    } else {
                        None
                    },
                    live_lateral_delay: sources.delay.get_lateral_delay().into(),
                    indicator: indicator::inputs(
                        &subscribers.state,
                        sources.control,
                        &params,
                        &publication.desire,
                        support.kick_no_lever,
                        desire_now,
                    )?,
                    turn_navigation,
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
                fresh = external.valid_at_publish();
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
            jetlink::publication(&mut messages, &external.status, fresh)?;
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
            if let Some(report) = publication.centre_line.report() {
                logger.emit(log_site!(), Record::text(Level::Info, report))?;
            }
            if publication.centre_line.looking() && calibration.calibrated() && !main_wide {
                publication.look(
                    &frame.buffer,
                    calibration.front(),
                    sources.calibration.get_height()?.try_get(0),
                );
            }
            if physical_turn_memory && !runtime.uses_usb() && !external_frame {
                let model = messages.model.get_root_as_reader::<event::Reader>();
                runtime.observe_turn_memory(model.ok().filter(|_| model_valid), &sources);
            }
            // A turn-intent candidate goes to the next frame's desire update
            // (LeverTurnIntent), which takes it only where the gates allow.
            if let Ok(model) = messages.model.get_root_as_reader::<event::Reader>() {
                turn_intent.observe(
                    logger,
                    model,
                    &subscribers.state,
                    inference_started,
                    &mut publication.desire,
                    // Native CD210 stores the current vision vector after the
                    // 12 scalar inputs. Never read the stale buffer on offload.
                    if external_frame || runtime.uses_usb() {
                        None
                    } else {
                        runtime.inputs.packed().get(12..)
                    },
                );
            }
            if usb_first_publication && runtime.uses_usb() {
                status.published();
                usb_first_publication = false;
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
                // carrot's handover rule (model_join.py), as for the Jetlink model.
                let join = join && !external_frame;
                // The messages are from the start of the frame: a slow frame does not make them old.
                let controlling = openpilot_driving_modeld::recovery::may_control(
                    inference_started,
                    valid[2],
                    received[2],
                    sources.control.get_lat_active() || sources.control.get_long_active(),
                );
                let previous = active_recovery.policy.state;
                let recovered = active_recovery
                    .observe(
                        now,
                        healthy,
                        now - camera_ready,
                        dropped.dropped > 0,
                        controlling,
                    )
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
                        status.flag("UsbGpuStartupFailed", false);
                        status.flag("UsbGpuLoading", true);
                        drops.reset_warmup();
                    }
                    Ok(None) if previous != active_recovery.policy.state => {
                        use openpilot_driving_modeld::recovery_policy::State;
                        logger.emit(
                            log_site!(),
                            Record::text(
                                Level::Info,
                                format!(
                                    "eGPU {:?} {}",
                                    active_recovery.policy.state, active_recovery.detail
                                ),
                            ),
                        )?;
                        match active_recovery.policy.state {
                            State::Recovering | State::Ready => status.flag("UsbGpuLoading", true),
                            State::Stopped => status.fail(),
                            _ => status.flag("UsbGpuLoading", false),
                        }
                    }
                    Ok(None) => {}
                    Err(error) => {
                        status.fail();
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
