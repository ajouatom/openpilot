use crate::{
    assets::Assets,
    policy::{JetlinkDelay, JETLINK_FRESH_NS},
    settings, wave, Error, Input, Playback, Policy,
};
use openpilot_beepd::{Clock, SystemClock};
use openpilot_cereal::{car_capnp::car_state::button_event::Type, log_capnp::event};
use openpilot_logging::{
    log_site,
    producer::Factory,
    record::{Level, Record},
};
use openpilot_messaging::{
    runtime::SubMaster,
    state::{Options, Topic},
};
use openpilot_params::Params;
use openpilot_portaudio::Stream;
use std::{
    path::PathBuf,
    sync::{
        atomic::{AtomicBool, AtomicU64, Ordering},
        Arc, Mutex,
    },
    time::Duration,
};
pub struct Config {
    pub assets: PathBuf,
    pub library: PathBuf,
    pub cycles: Option<u64>,
}
fn monotonic() -> Result<f64, Error> {
    SystemClock
        .monotonic()
        .map_err(|_| Error::Contract("monotonic clock"))
}
fn input(subscriber: &SubMaster) -> Result<Input, Error> {
    let selfdrive = subscriber.state.topic("selfdriveState")?;
    let carrot = subscriber.state.topic("carrotMan")?;
    let pressure = subscriber.state.topic("soundPressure")?;
    let car = subscriber.state.topic("carState")?;
    let mut input = Input {
        now: monotonic()?,
        updated_selfdrive: selfdrive.updated,
        updated_carrot: carrot.updated,
        selfdrive_received: selfdrive.receive_time,
        ..Input::default()
    };
    if let event::Which::SelfdriveState(message) = selfdrive
        .event()?
        .which()
        .map_err(|_| Error::Contract("selfdriveState union"))?
    {
        let message = message?;
        input.enabled = message.get_enabled();
        input.alert_type = message
            .get_alert_type()?
            .to_string()
            .map_err(|_| Error::Contract("alert type UTF-8"))?;
        input.alert = message
            .get_alert_sound()
            .map(u16::from)
            .unwrap_or_else(|capnp::NotInSchema(value)| value);
    }
    if let event::Which::CarrotMan(message) = carrot
        .event()?
        .which()
        .map_err(|_| Error::Contract("carrotMan union"))?
    {
        input.countdown = message?.get_left_sec();
    }
    if pressure.updated {
        if let event::Which::SoundPressure(message) = pressure
            .event()?
            .which()
            .map_err(|_| Error::Contract("soundPressure union"))?
        {
            input.pressure = Some(f64::from(message?.get_sound_pressure_weighted_db()));
        }
    }
    if let event::Which::CarState(message) = car
        .event()?
        .which()
        .map_err(|_| Error::Contract("carState union"))?
    {
        for button in message?.get_button_events()? {
            if button.get_type() == Ok(Type::MainCruise) {
                input.main_buttons.push(button.get_pressed());
            }
        }
    }
    Ok(input)
}

fn jetlink_delay_subscriber(playback: &mut Playback) -> Option<SubMaster> {
    let result = (|| -> Result<SubMaster, Error> {
        let samples = wave::mono_48k(include_bytes!("../assets/jetlink_delay_ko.wav"))?;
        // SubMaster rejects a malformed batch. Keep optional model traffic in its own batch.
        let subscriber = SubMaster::for_runtime(&["modelV2"], Options::default())?;
        playback.jetlink_delay_samples = samples;
        Ok(subscriber)
    })();
    result
        .inspect_err(|error| eprintln!("soundd Jetlink delay voice disabled: {error}"))
        .ok()
}

fn fresh(topic: &Topic, now: f64, now_ns: u64, max_age_ns: u64) -> bool {
    topic.fresh(now, max_age_ns as f64 / 1e9)
        && topic.log_mono_time != 0
        && now_ns
            .checked_sub(topic.log_mono_time)
            .is_some_and(|age| age <= max_age_ns)
}

fn jetlink_delay(subscriber: &SubMaster, now: f64, now_ns: u64) -> Option<JetlinkDelay<'_>> {
    let topic = subscriber.state.topic("modelV2").ok()?;
    if !topic.updated || !fresh(topic, now, now_ns, JETLINK_FRESH_NS) {
        return None;
    }
    let event::Which::ModelV2(model) = topic.event().ok()?.which().ok()? else {
        return None;
    };
    let model = model.ok()?;
    let status = model.get_jetlink().ok()?;
    Some(JetlinkDelay {
        generation: status.get_generation().ok()?.to_str().ok()?,
        model_time: topic.log_mono_time,
        // This schema reports execution time only on the current frame.
        delay_time: if status.get_source()
            == Ok(openpilot_cereal::log_capnp::jetlink_frame_status::Source::Jetlink)
            && status.get_phase().ok()?.as_bytes() == b"ACTIVE"
            && status.get_validated()
            && !status.get_loss_latched()
            && status.get_frame_id() == model.get_frame_id()
            && status.get_execution_ms().is_finite()
            && status.get_execution_ms() >= 50.
        {
            topic.log_mono_time
        } else {
            0
        },
    })
}

pub fn run(config: Config, stop: Arc<AtomicBool>) -> Result<(), Error> {
    let factory = Factory::for_runtime()?;
    let mut logger = factory.logger();
    let params = Params::for_runtime()?;
    let tizi = openpilot_hardware_info::for_runtime().get_device_type()? == "tizi";
    let assets = Assets {
        root: config.assets,
        tizi,
        engage_volume: f64::from(settings::integer(&params, "SoundVolumeAdjustEngage")?) / 100.,
    };
    let mut language = settings::language(&params, &mut logger)?;
    let mut policy = Policy::new(assets.load(&language, &mut logger)?, tizi);
    let mut jetlink_subscriber = jetlink_delay_subscriber(&mut policy.playback);
    let policy = Arc::new(Mutex::new(policy));
    let status = Arc::new(AtomicU64::new(0));
    let callback_policy = Arc::clone(&policy);
    let callback_status = Arc::clone(&status);
    let mut stream = Stream::load(
        &config.library,
        Box::new(move |output, flags| {
            callback_status.fetch_or(flags, Ordering::Relaxed);
            match callback_policy.lock() {
                Ok(mut state) => state.playback.render(output).is_ok(),
                Err(_) => false,
            }
        }),
    )?;
    let mut subscriber = SubMaster::for_runtime(
        &["selfdriveState", "soundPressure", "carrotMan", "carState"],
        Options::default(),
    )?;
    for attempt in 0..10 {
        if stop.load(Ordering::Relaxed) {
            return Ok(());
        }
        match stream.open() {
            Ok(()) => break,
            Err(error) => {
                println!("get_stream failed, trying again");
                for _ in 0..150 {
                    if stop.load(Ordering::Relaxed) {
                        return Ok(());
                    }
                    std::thread::sleep(Duration::from_millis(20));
                }
                if attempt == 9 {
                    return Err(error.into());
                }
            }
        }
    }
    stream.start()?;
    let message = format!(
        "soundd stream started: samplerate=48000 channels=1 dtype=float32 device={} blocksize=4096",
        stream.device()?
    );
    logger.emit(log_site!(), Record::text(Level::Info, message.clone()))?;
    println!("{message}");
    let mut next = monotonic()? + 0.05;
    let mut language_check = 0.;
    let mut cycles = 0_u64;
    while !stop.load(Ordering::Relaxed) {
        subscriber.update(Duration::ZERO)?;
        let jetlink_subscriber = jetlink_subscriber.as_mut().and_then(|subscriber| {
            subscriber.update(Duration::ZERO).ok()?;
            Some(&*subscriber)
        });
        let now = monotonic()?;
        if now >= language_check {
            language_check = now + 1.;
            let candidate = settings::language(&params, &mut logger)?;
            if language != candidate {
                language = candidate;
                let sounds = assets.load(&language, &mut logger)?;
                let mut state = policy
                    .lock()
                    .map_err(|_| Error::Contract("sound state lock poisoned"))?;
                state.playback.sounds = sounds;
                state.playback.frame = 0;
                logger.emit(
                    log_site!(),
                    Record::text(
                        Level::Info,
                        format!(
                            "soundd language changed: {language} ({})",
                            settings::directory(&language)
                        ),
                    ),
                )?;
            }
        }
        let input = input(&subscriber)?;
        let now_ns = (input.now * 1e9).round() as u64;
        let model = jetlink_subscriber.and_then(|model| jetlink_delay(model, input.now, now_ns));
        // selfdrived only publishes onroad. Its enabled state is irrelevant to this notice.
        let selfdrive_ready = input.alert == 0
            && subscriber
                .state
                .topic("selfdriveState")
                .is_ok_and(|topic| fresh(topic, input.now, now_ns, JETLINK_FRESH_NS));
        let unsupported = {
            let mut state = policy
                .lock()
                .map_err(|_| Error::Contract("sound state lock poisoned"))?;
            let unsupported = state.step(&input);
            state.step_jetlink_delay(now_ns, model, selfdrive_ready);
            unsupported
        };
        if let Some(alert) = unsupported {
            logger.emit(
                log_site!(),
                Record::text(
                    Level::Error,
                    format!("soundd received unsupported alert {alert}"),
                ),
            )?;
        }
        let flags = status.swap(0, Ordering::Relaxed);
        if flags != 0 {
            logger.emit(
                log_site!(),
                Record::text(
                    Level::Warning,
                    format!("soundd stream over/underflow: {flags}"),
                ),
            )?;
        }
        let remaining = next - monotonic()?;
        next += 0.05;
        if remaining > 0. {
            std::thread::sleep(Duration::from_secs_f64(remaining));
        } else {
            println!("soundd lagging by {:.2} ms", -remaining * 1000.);
        }
        if !stream.active()? {
            return Err(Error::Contract("soundd stream inactive"));
        }
        policy
            .lock()
            .map_err(|_| Error::Contract("sound state lock poisoned"))?
            .adjust = f64::from(settings::integer(&params, "SoundVolumeAdjust")?) / 100.;
        cycles += 1;
        if config.cycles.is_some_and(|limit| cycles >= limit) {
            break;
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use openpilot_cereal::log_capnp::jetlink_frame_status;

    #[test]
    fn only_fresh_valid_active_packets_report_delays() {
        let mut model = SubMaster::detached(&["modelV2"], Options::default()).unwrap();
        assert!(jetlink_delay(&model, 10., 10_000_000_000).is_none());
        let packet = |valid, stamp, source, ms, frame_id| {
            let mut packet = capnp::message::Builder::new_default();
            let mut root = packet.init_root::<event::Builder>();
            root.set_valid(valid);
            root.set_log_mono_time(stamp);
            let mut model = root.init_model_v2();
            model.set_frame_id(42);
            let mut status = model.init_jetlink();
            status.set_frame_id(frame_id);
            status.set_source(source);
            status.set_phase("ACTIVE");
            status.set_validated(true);
            status.set_generation("peer");
            status.set_execution_ms(ms);
            capnp::serialize::write_message_to_words(&packet)
        };
        for (now, valid, stamp) in [(9.90, false, 9_900_000_000), (9.95, true, 9_000_000_000)] {
            model
                .state
                .update(
                    now,
                    &[packet(
                        valid,
                        stamp,
                        jetlink_frame_status::Source::Jetlink,
                        50.,
                        42,
                    )],
                )
                .unwrap();
            assert!(jetlink_delay(&model, now, (now * 1e9).round() as u64).is_none());
        }
        model
            .state
            .update(
                10.,
                &[packet(
                    true,
                    10_000_000_000,
                    jetlink_frame_status::Source::Jetlink,
                    50.,
                    42,
                )],
            )
            .unwrap();
        let delay = jetlink_delay(&model, 10., 10_000_000_000).unwrap();
        assert_eq!(
            (delay.generation, delay.delay_time),
            ("peer", 10_000_000_000)
        );
        use jetlink_frame_status::Source;
        for (i, (source, ms, frame_id)) in [
            (Source::Jetlink, 49.9, 42),
            (Source::Jetlink, 60., 41),
            (Source::Jetlink, f32::NAN, 42),
            (Source::Native, 60., 42),
        ]
        .into_iter()
        .enumerate()
        {
            let stamp = 10_050_000_000 + i as u64 * 50_000_000;
            let now = stamp as f64 / 1e9;
            model
                .state
                .update(now, &[packet(true, stamp, source, ms, frame_id)])
                .unwrap();
            assert_eq!(jetlink_delay(&model, now, stamp).unwrap().delay_time, 0);
        }
    }
}
