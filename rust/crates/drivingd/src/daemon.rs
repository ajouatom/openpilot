use crate::{process, Options};
use openpilot_cereal::{car_capnp::car_params, custom_capnp::carrot_man, log_capnp::event};
use openpilot_desire::{command::CommandReader, helper::DesireHelper};
use openpilot_driving_modeld::{
    bus::{self, Inputs},
    diagnostics::{thread_cpu, FrameTiming},
    indicator, jetlink,
    navigation::CommandSource,
    noo, noo_aux,
    parallax::{self, Parallax},
    parameters,
    publication::{Output, Publication, Sources},
    state::State,
    usb_selection, worldview_cam, Error,
};
use openpilot_jetlink::model_spec::WorldViewMode;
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
    let wanted = openpilot_driving_modeld::internal_model::selected(
        parameters::integer(&params, "InternalDrivingModel").unwrap_or(0),
    );
    let mut selection_error = None;
    let alternative =
        if wanted.directory == openpilot_driving_modeld::internal_model::CD210.directory {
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
    if runtime.takes_route() {
        if let Some(error) = process::too_slow(&mut runtime, &mut main, stop, logger)? {
            selection_error = Some(error);
            drop(runtime);
            runtime = process::model(&catalog, &layout, logger)?;
        }
    }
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
        .with_kick(support.kick)
        .with_tesla(tesla_signals, (process::monotonic() * 1e9) as u64)
        .with_assistant(&fingerprint, native_voice),
    );
    let mut wv_policy = openpilot_driving_modeld::worldview::Policy::read(&params);
    let mut wv_allow_coarse = params
        .get("WorldViewAllowCoarseTurn")
        .ok()
        .flatten()
        .filter(|v| !v.is_empty())
        .as_deref()
        .unwrap_or(b"0")
        == b"1";
    let mut wv_controller = openpilot_driving_modeld::worldview::Controller::default();
    let mut wv_unified = openpilot_driving_modeld::worldview_u1::UnifiedProcessor::default();
    if let Ok(cfg) = parameters::desire_config(&params) {
        publication.desire.config = cfg;
    }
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
    let mut native_warp = worldview_cam::NativeWarp::default();
    // Carrot's Springbock with Parallax: local head for phone v3, host head for Jetson v2.
    let mut parallax: Option<Parallax> = None;
    let mut parallax_kind: Option<bool> = None;
    let mut external_display = jetlink::ModelStatusWriter::new(std::path::Path::new(
        openpilot_jetlink::status::MODEL_STATUS,
    ));
    let mut frame_count = 0u64;
    let mut noo_aux_filter = noo_aux::Filter::default();
    let mut kr47: Option<openpilot_driving_modeld::kr47::Kr47> = None;
    // Set while frames are answered by the peer model only.
    let mut internal_stale = false;
    // Consecutive Jetlink frames whose model velocity.x[0] contradicts carState.vEgo.
    let mut jetlink_speed_mismatch_streak = 0u8;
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
        if frame_count.is_multiple_of(20) {
            let next_policy = openpilot_driving_modeld::worldview::Policy::read(&params);
            wv_allow_coarse = params
                .get("WorldViewAllowCoarseTurn")
                .ok()
                .flatten()
                .filter(|v| !v.is_empty())
                .as_deref()
                .unwrap_or(b"0")
                == b"1";
            if next_policy != wv_policy {
                wv_policy = next_policy;
                if let Ok(cfg) = parameters::desire_config(&params) {
                    publication.desire.config = cfg;
                }
            }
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
            desire: i32::from(publication.desire.model_desire()),
            is_rhd: sources.monitoring.get_is_r_h_d(),
            lateral_time: lateral,
            longitudinal_time: longitudinal,
            speed: f64::from(sources.car.get_v_ego()),
        };
        runtime.update_route(!internal_stale);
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
        let command_source = if usb_navigation.is_some() {
            CommandSource::Configured
        } else if !external.navigation_model() {
            CommandSource::Disabled
        } else if external.noo_v8() {
            CommandSource::NooV8
        } else if external.kr47_model() {
            CommandSource::Kr47
        } else if external.selected_sha() == openpilot_jetlink::jetson_pick::N16_SHA {
            CommandSource::N16
        } else {
            CommandSource::Configured
        };
        navigation_input.select(command_source);
        // Build NOO every frame for mode 2, otherwise only for the 5 Hz log.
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
        let mut navigation = navigation_input
            .update(v_ego, || match noo_vector {
                Some(vector) => noo::without_recognizer(vector),
                None => noo::model_vector(&navi_only()),
            })
            .unwrap_or([0.; openpilot_modeld::navigation::NAVIGATION_LEN]);
        if command_source == CommandSource::Kr47 && external.kr47() && !dropped.prepare_only {
            kr47.get_or_insert_default().prepare(
                &mut navigation,
                &subscribers.state,
                &sources,
                &publication.desire,
                frame.metadata.frame_id,
                &external.status.generation,
                noo_now,
            );
        } else {
            kr47 = None;
        }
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
        let desired_parallax = if external.host_parallax().is_some() {
            Some(true)
        } else if external.parallax_model() {
            Some(false)
        } else {
            None
        };
        if parallax_kind != desired_parallax {
            parallax_kind = desired_parallax;
            parallax = None;
            if let Some(host) = parallax_kind {
                let created = if host {
                    Parallax::new_host()
                } else {
                    Parallax::new()
                };
                match created {
                    Ok(ready) => parallax = Some(ready),
                    Err(error) => {
                        logger.emit(
                            log_site!(),
                            Record::text(Level::Error, format!("Parallax unavailable: {error}")),
                        )?;
                    }
                }
            }
        }
        let calibrated = calibration.angles();
        let mut turn = openpilot_jetlink::noo_v8::Turn::default();
        let mut host_parallax_tail = None;
        if let Some(parallax) = &mut parallax {
            let speed = parallax.observe(
                &subscribers.state,
                sources.car,
                &params,
                parallax::Frame {
                    id: frame.metadata.frame_id,
                    eof: frame.metadata.timestamp_eof,
                    sof: frame.metadata.timestamp_sof,
                    extra_sof: extra_frame.metadata.timestamp_sof,
                    calibrated: extra.is_some() && calibrated.is_some() && !dropped.prepare_only,
                    right_hand_drive: sources.monitoring.get_is_r_h_d(),
                },
                inference_started,
            )?;
            if external.noo_v8() {
                // carrot's noo_v8.pack: no turn without the car's motion.
                if speed.is_none() {
                    navigation.fill(0.);
                }
                turn.speed = speed.unwrap_or_default();
                turn.route = navigation_input.route(&navigation);
            }
            if let Some(mode) = external.host_parallax() {
                let layout = extra_frame.buffer.layout;
                let wide = calibrated.map(|rpy| parallax::Wide {
                    luma: extra_frame.buffer.bytes(),
                    stride: layout.stride,
                    width: layout.width,
                    height: layout.height,
                    rpy,
                });
                let live_route_id = if mode.is_noo_v8() && turn.route.map {
                    turn.route.id
                } else {
                    0
                };
                host_parallax_tail = Some(parallax.prepare_host_wire(
                    mode,
                    sources.car,
                    wide,
                    &navigation,
                    live_route_id,
                )?);
            }
        }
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
                turn,
                host_parallax_tail,
            },
            |mode, warped| {
                use openpilot_jetlink::Error as LinkError;
                let road = &frame.buffer;
                let wide = &extra_frame.buffer;
                let transforms = [calibration.main(), calibration.extra()];
                let native_error = |error: Error| LinkError::Native(error.to_string());
                match mode {
                    WorldViewMode::None | WorldViewMode::UnifiedV1 => {
                        *warped = runtime
                            .warp_for_jetlink(road, wide, transforms)
                            .map_err(native_error)?;
                    }
                    WorldViewMode::DualWideV2 => {
                        let n = openpilot_jetlink::contract::WARPED_BYTES;
                        warped.resize(n + worldview_cam::ROI_BYTES, 0);
                        let (ls2, roi) = warped.split_at_mut(n);
                        runtime
                            .warp_for_jetlink_into(road, wide, transforms, ls2)
                            .map_err(native_error)?;
                        // A wide-only input has no calibrated road ROI.
                        worldview_cam::crop_roi_c_tri384(
                            road.nv12(),
                            calibrated.filter(|_| !main_wide),
                            roi,
                        );
                    }
                    WorldViewMode::NativeRgbV3 { height, width } => {
                        if main_wide || extra.is_none() {
                            return Err(LinkError::Contract(
                                "native RGB requires road and wide cameras",
                            ));
                        }
                        native_warp
                            .warp_native_rgb(
                                road.nv12(),
                                wide.nv12(),
                                calibrated,
                                height,
                                width,
                                warped,
                            )
                            .map_err(LinkError::Contract)?;
                    }
                }
                Ok(())
            },
        );
        jetlink::persist(&params, &mut external_stored, &external.status)?;
        // carrot's JoiningModel.run: a frame the peer model answers is not also
        // run on the internal model. The internal model's history goes stale
        // meanwhile and is cleared before its next run.
        let external_frame = external.awaiting_frame() && !runtime.uses_usb();
        if let Some(parallax) = &mut parallax {
            if external.status.decision.reset_required {
                parallax.reset();
            }
            if external.host_parallax().is_none() {
                // Local head (phone v3): runs while the phone has this frame, on
                // the features of the frame before.
                parallax.step(external.take_row(), external_frame)?;
            }
        }
        let prediction = if external_frame {
            internal_stale = true;
            Ok(None)
        } else {
            if internal_stale {
                runtime.reset_internal()?;
                runtime.update_inputs(model_controls);
                internal_stale = false;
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
        let mut prediction = external.finish(prediction);
        if external_frame {
            if let Some(ref pred) = prediction {
                let model_v0 = f64::from(pred.plan[0][3]);
                if v_ego > 3.0 && (!model_v0.is_finite() || (model_v0 - v_ego).abs() > 2.0) {
                    jetlink_speed_mismatch_streak = jetlink_speed_mismatch_streak.saturating_add(1);
                    if jetlink_speed_mismatch_streak >= 3 {
                        let reason = format!(
                            "Jetlink velocity.x[0] ({model_v0:.2} m/s) disagrees with vEgo ({v_ego:.2} m/s) for {jetlink_speed_mismatch_streak} frames"
                        );
                        logger.emit(log_site!(), Record::text(Level::Error, reason.clone()))?;
                        external.reject_output(reason);
                        prediction = None;
                        jetlink_speed_mismatch_streak = 0;
                    }
                } else {
                    jetlink_speed_mismatch_streak = 0;
                }
            } else {
                jetlink_speed_mismatch_streak = 0;
            }
        } else {
            jetlink_speed_mismatch_streak = 0;
        }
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
        jetlink::persist(&params, &mut external_stored, &external.status)?;
        external_display.update_selected(
            &external.status,
            &external.detail,
            openpilot_jetlink::now_ns() as f64 / 1e9,
            external.selected_sha(),
        )?;
        let model_execution_time = start.elapsed().as_secs_f64();
        let inference_finished = process::monotonic();
        let inference_cpu_ms = (thread_cpu() - inference_cpu_start) * 1000.0;
        let published = prediction.is_some();
        let mut model_valid = false;
        if let Some(mut prediction) = prediction {
            // Use the current lines for desire, but commit the filter only once
            // this frame has passed the same publication deadline as modelV2.
            let kr_lateral_copy = prediction.kr_lateral;
            let policy_trace = kr_lateral_copy.as_ref().map(|t| (t, &navigation));
            let mut noo_line_block = [false; 2];
            let pending_aux = prediction.noo_aux.map(|aux| {
                let aux_now = process::monotonic();
                let mut next = noo_aux_filter.clone();
                next.set_vision(noo_aux::read_vision(&subscribers.state, aux_now));
                let out = next.update(&aux, v_ego, aux_now);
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
            let answer = match (&mut parallax, external.row()) {
                (Some(parallax), Some(row)) => {
                    Some(parallax.answer(row, external.noo_v8(), sources.car, &turn.route)?)
                }
                _ => None,
            };
            if external.status.decision.reset_required {
                wv_unified.reset();
            }
            let (wv_curvature, wv_lc_cmd) = if let (Some(slices), Some(row)) = (
                external.worldview_slices(),
                (external.status.decision.source == openpilot_jetlink::transition::Source::Jetlink)
                    .then(|| external.row())
                    .flatten(),
            ) {
                let u = wv_unified.process(
                    &mut prediction,
                    row,
                    slices,
                    wv_policy,
                    wv_allow_coarse,
                    now,
                    (external.status.execution_ms.max(0.0) * 1000.0) as u32,
                    v_ego,
                    lateral,
                    longitudinal,
                    sources.car.get_can_valid() && !sources.car.get_can_timeout(),
                    sources.control.get_lat_active(),
                    sources.car.get_steering_pressed(),
                    sources.car.get_steer_fault_temporary()
                        || sources.car.get_steer_fault_permanent(),
                    sources.car.get_left_blinker(),
                    sources.car.get_right_blinker(),
                    publication.desire.lane_change_state == openpilot_desire::types::State::Off,
                );
                (u.curvature_override, u.lane_change_cmd)
            } else {
                wv_unified.reset();
                let wv_sample = openpilot_driving_modeld::worldview::read(&subscribers.state, now);
                let wv_decision = wv_controller.step(
                    wv_policy,
                    wv_sample,
                    sources.car.get_can_valid() && !sources.car.get_can_timeout(),
                    sources.control.get_lat_active(),
                    sources.car.get_steering_pressed(),
                    sources.car.get_steer_fault_temporary()
                        || sources.car.get_steer_fault_permanent(),
                    sources.car.get_left_blinker(),
                    sources.car.get_right_blinker(),
                    publication.desire.lane_change_state == openpilot_desire::types::State::Off,
                );
                (wv_decision.curvature, wv_decision.lane_change_cmd)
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
                    curvature: wv_curvature
                        .or_else(|| answer.as_ref().and_then(|answer| answer.noo_curvature)),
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
                },
                || config.clone().unwrap_or_default(),
                |allowed| {
                    commands
                        .read(allowed, process::monotonic())
                        .or_else(|| allowed.then_some(wv_lc_cmd).flatten().map(str::to_owned))
                },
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
                    &noo_aux::message(
                        &aux,
                        &out,
                        frame.metadata.frame_id,
                        mono_ns,
                        boot_ns,
                        policy_trace,
                    )?,
                )?;
            }
            fresh = fresh && external.valid_at_publish();
            // A Jetlink frame may expire while publication is built.
            model_valid &= fresh;
            if model_valid {
                if let Some(kr) = kr47.as_mut() {
                    kr.commit(&prediction, sources.car.get_v_ego());
                }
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
            jetlink::persist(&params, &mut external_stored, &external.status)?;
            jetlink::publication(&mut messages, &external.status, fresh)?;
            if let (Some(parallax), Some(answer)) = (&mut parallax, &answer) {
                let now = process::monotonic();
                let model_curvature = messages.model_curvature;
                let event::ModelV2(model) = messages.model.get_root::<event::Builder>()?.which()?
                else {
                    return Err(Error::Contract("model output event"));
                };
                parallax.publish(
                    model?,
                    answer,
                    &prediction,
                    sources.car,
                    sources.control.get_lat_active()
                        && sources.car.get_can_valid()
                        && subscribers.state.topic("carControl")?.fresh(now, 0.15)
                        && publication.desire.lane_change_state
                            == openpilot_desire::types::State::Off,
                    model_curvature,
                    inference_started,
                    now,
                )?;
            }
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
        if !model_valid || !external.kr47() {
            kr47 = None;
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
