use crate::{
    diagnostics,
    media::{Packet, VideoSpec, VideoWriter},
    writer::Logger,
    Error,
};
use openpilot_cereal::log_capnp::{encode_data, event, init_data::DeviceType};
use openpilot_logging::{log_site, record::Level};
use openpilot_msgq::Publisher;
use openpilot_params::Params;

/// Audio is recorded when `RecordAudio` asks for it, never on a C3X Lite:
/// it has no microphone, and qcamera would hold its frames for audio that
/// never comes.
pub fn record_audio(params: &Params) -> Result<bool, Error> {
    Ok(audio_wanted(
        params.get_bool("RecordAudio")?,
        params.get_bool("HardwareC3xLite")?,
    ))
}

fn audio_wanted(record_audio: bool, c3x_lite: bool) -> bool {
    record_audio && !c3x_lite
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Stream {
    Road,
    Wide,
    Driver,
    Qroad,
}

impl Stream {
    fn service(self) -> &'static str {
        match self {
            Self::Road => "roadEncodeData",
            Self::Wide => "wideRoadEncodeData",
            Self::Driver => "driverEncodeData",
            Self::Qroad => "qRoadEncodeData",
        }
    }

    /// Position in `Rotation::stream_seen_ns`.
    pub fn index(self) -> usize {
        match self {
            Self::Road => 0,
            Self::Wide => 1,
            Self::Driver => 2,
            Self::Qroad => 3,
        }
    }

    pub fn from_service(name: &str) -> Option<Self> {
        match name {
            "roadEncodeData" => Some(Self::Road),
            "wideRoadEncodeData" => Some(Self::Wide),
            "driverEncodeData" => Some(Self::Driver),
            "qRoadEncodeData" => Some(Self::Qroad),
            _ => None,
        }
    }

    fn data(self, event: event::Reader<'_>) -> Result<encode_data::Reader<'_>, Error> {
        match (self, event.which()?) {
            (Self::Road, event::RoadEncodeData(data))
            | (Self::Wide, event::WideRoadEncodeData(data))
            | (Self::Driver, event::DriverEncodeData(data))
            | (Self::Qroad, event::QRoadEncodeData(data)) => Ok(data?),
            _ => Err(Error::Invalid("encoder event does not match service")),
        }
    }

    fn filename(self) -> &'static str {
        match self {
            Self::Road => "fcamera.hevc",
            Self::Wide => "ecamera.hevc",
            Self::Driver => "dcamera.hevc",
            Self::Qroad => "qcamera.ts",
        }
    }
}

#[derive(Default)]
struct SegmentNumbers {
    offset: Option<i64>,
    last: Option<(u64, u32, i32)>,
}

impl SegmentNumbers {
    fn map(
        &mut self,
        segment: i32,
        encode_id: u32,
        timestamp: u64,
        logger_part: i32,
    ) -> Option<(i64, bool)> {
        let mut restarted = false;
        if let Some((last_time, last_id, last_segment)) = self.last {
            if timestamp < last_time {
                return None;
            }
            // A new encoder starts both counters again. An ordinary packet
            // behind logger_part must never shift the following segments.
            restarted = timestamp > last_time && encode_id < last_id && segment <= last_segment;
        }
        let base = i64::from(segment) - i64::from(logger_part);
        if restarted {
            self.offset = Some(base);
        }
        let offset = *self.offset.get_or_insert(base);
        self.last = Some((timestamp, encode_id, segment));
        Some((i64::from(segment) - offset, restarted))
    }
}

pub struct Encoder {
    pub stream: Stream,
    pub writer: Option<VideoWriter>,
    segments: SegmentNumbers,
    current_segment: i32,
    queue: std::collections::VecDeque<(i64, Vec<u8>)>,
    // rawAudioData from micd is 16 kHz mono; remember any observed source rate.
    pub audio_rate: u32,
    pub include_audio: bool,
    record: bool,
    driver_status: Option<Publisher>,
    driver_paused: bool,
    driver_resume_ns: u64,
    dropped_frames: u64,
}

#[derive(Default)]
pub struct Outcome {
    pub part: Option<i64>,
    pub bytes: usize,
}

impl Encoder {
    pub fn new(stream: Stream, params: &Params, device: DeviceType) -> Result<Self, Error> {
        let road = params.get("RecordRoadCam")?.unwrap_or_default();
        let road = String::from_utf8_lossy(&road);
        let road = if road.is_empty() {
            0
        } else {
            let value = road.trim_start_matches(|character: char| character.is_ascii_whitespace());
            let sign = usize::from(value.starts_with(['+', '-']));
            let end = sign + value[sign..].bytes().take_while(u8::is_ascii_digit).count();
            value[..end]
                .parse::<i32>()
                .map_err(|_| Error::Invalid("invalid RecordRoadCam integer"))?
        };
        let record = match stream {
            Stream::Road => road > 0,
            Stream::Wide => road > 1,
            // Local C4 recording is independent of the DM preview and the upload preference.
            Stream::Driver => device == DeviceType::Mici || params.get_bool("RecordFront")?,
            Stream::Qroad => true,
        };
        let driver_status = if stream == Stream::Driver && record {
            let service = openpilot_messaging::services::lookup("driverEncodeIdx")
                .ok_or(Error::Invalid("driver index service missing"))?;
            Some(Publisher::for_runtime(service.name, service.queue_size)?)
        } else {
            None
        };
        Ok(Self {
            stream,
            writer: None,
            segments: SegmentNumbers::default(),
            current_segment: -1,
            queue: Default::default(),
            audio_rate: 16_000,
            include_audio: stream == Stream::Qroad && record_audio(params)?,
            record,
            driver_status,
            driver_paused: false,
            driver_resume_ns: 0,
            dropped_frames: 0,
        })
    }

    pub(crate) fn observe_car_state(&mut self, bytes: &[u8]) -> Result<(), Error> {
        let message =
            capnp::serialize::read_message_from_flat_slice(&mut &*bytes, Default::default())?;
        let event = message.get_root::<event::Reader>()?;
        if let event::CarState(car) = event.which()? {
            if event.get_valid() {
                let paused = car?.get_driver_recording_paused();
                if self.driver_paused && !paused {
                    self.driver_resume_ns = event.get_log_mono_time();
                }
                if paused {
                    // Keep the current file open: reopening it in this segment would truncate it.
                    self.current_segment = -1;
                }
                self.driver_paused = paused;
            }
        }
        Ok(())
    }

    pub fn handle(&mut self, logger: &mut Logger, bytes: Vec<u8>) -> Result<Outcome, Error> {
        let message = capnp::serialize::read_message_from_flat_slice(
            &mut bytes.as_slice(),
            Default::default(),
        )?;
        let event = message.get_root::<event::Reader>()?;
        let data = self.stream.data(event)?;
        let index = data.get_idx()?;
        let Some((part, restarted)) = self.segments.map(
            index.get_segment_num(),
            index.get_encode_id(),
            event.get_log_mono_time(),
            logger.part,
        ) else {
            return Ok(Outcome::default());
        };
        if restarted {
            self.queue.clear();
        }
        let mut written = 0;
        match part.cmp(&i64::from(logger.part)) {
            std::cmp::Ordering::Equal => written = self.write(logger, &bytes)?,
            std::cmp::Ordering::Greater => {
                if self.queue.len() < 201 {
                    self.queue.push_back((part, bytes));
                } else {
                    diagnostics::limited(&diagnostics::SEGMENT_QUEUE, log_site!(), || {
                        format!(
                            "{}: dropping frame, queue is too large",
                            self.stream.service()
                        )
                    });
                }
            }
            // The logger already closed this segment.
            std::cmp::Ordering::Less => {}
        }
        Ok(Outcome {
            part: Some(part),
            bytes: written,
        })
    }

    pub fn flush_current(&mut self, logger: &mut Logger) -> Result<usize, Error> {
        let current = i64::from(logger.part);
        let mut written = 0;
        while self.queue.front().is_some_and(|(part, _)| *part <= current) {
            let (part, bytes) = self.queue.pop_front().expect("front exists");
            if part == current {
                written += self.write(logger, &bytes)?;
            }
        }
        Ok(written)
    }

    fn write(&mut self, logger: &mut Logger, bytes: &[u8]) -> Result<usize, Error> {
        let message =
            capnp::serialize::read_message_from_flat_slice(&mut &*bytes, Default::default())?;
        let event = message.get_root::<event::Reader>()?;
        let data = self.stream.data(event)?;
        let index = data.get_idx()?;
        // Apply the same gate to queued packets when their segment rotates in.
        if self.stream == Stream::Driver
            && (self.driver_paused || index.get_timestamp_eof() < self.driver_resume_ns)
        {
            self.current_segment = -1;
            return Ok(0);
        }
        let keyframe = index.get_flags() & 8 != 0;
        let timestamp_us = i64::try_from(index.get_timestamp_eof() / 1000)?;
        if self.current_segment != logger.part {
            if !keyframe {
                self.dropped_frames = self.dropped_frames.wrapping_add(1);
                return Ok(0);
            }
            if self.record && self.writer.is_none() {
                self.writer = Some(VideoWriter::open(
                    &logger.path()?.join(self.stream.filename()),
                    VideoSpec {
                        width: data.get_width(),
                        height: data.get_height(),
                        fps: 20,
                        audio_rate: self.include_audio.then_some(self.audio_rate),
                        codec: index.get_type()?,
                    },
                )?);
            }
            if self.dropped_frames > 0 {
                diagnostics::emit(
                    log_site!(),
                    Level::Warning,
                    format!(
                        "{}: dropped {} non iframe packets before init",
                        self.stream.service(),
                        self.dropped_frames
                    ),
                );
                self.dropped_frames = 0;
            }
            if let Some(writer) = &mut self.writer {
                writer.write(Packet {
                    data: data.get_header()?,
                    timestamp_us,
                    configuration: true,
                    keyframe: false,
                })?;
            }
            self.current_segment = logger.part;
        }
        if let Some(writer) = &mut self.writer {
            writer.write(Packet {
                data: data.get_data()?,
                timestamp_us,
                configuration: false,
                keyframe,
            })?;
        }
        let mut message = capnp::message::Builder::new_default();
        let mut output = message.init_root::<event::Builder>();
        output.set_valid(event.get_valid());
        output.set_log_mono_time(event.get_log_mono_time());
        match self.stream {
            Stream::Road => output.set_road_encode_idx(index)?,
            Stream::Wide => output.set_wide_road_encode_idx(index)?,
            Stream::Driver => output.set_driver_encode_idx(index)?,
            Stream::Qroad => output.set_q_road_encode_idx(index)?,
        }
        let bytes = capnp::serialize::write_message_to_words(&message);
        if let Some(status) = &mut self.driver_status {
            if self.writer.as_ref().is_some_and(VideoWriter::healthy) {
                status.send(&bytes)?;
            }
        }
        logger.write(&bytes, true)?;
        Ok(bytes.len())
    }

    pub fn close(&mut self) -> Result<(), Error> {
        if let Some(writer) = self.writer.take() {
            writer.close()?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use openpilot_cereal::log_capnp::encode_index;
    use std::{fs, time::Duration};

    fn car_state(time: u64, valid: bool, paused: bool) -> Vec<u8> {
        let mut msg = capnp::message::Builder::new_default();
        let mut event = msg.init_root::<event::Builder>();
        event.set_log_mono_time(time);
        event.set_valid(valid);
        event.init_car_state().set_driver_recording_paused(paused);
        capnp::serialize::write_message_to_words(&msg)
    }

    fn driver_frame(part: i32, id: u32, eof: u64, keyframe: bool) -> Vec<u8> {
        let mut msg = capnp::message::Builder::new_default();
        let mut event = msg.init_root::<event::Builder>();
        event.set_log_mono_time(1_000 + u64::from(id));
        event.set_valid(true);
        let mut data = event.init_driver_encode_data();
        data.set_data(&[id as u8]);
        if keyframe {
            data.set_header(b"H");
        }
        let mut index = data.init_idx();
        index.set_flags(if keyframe { 8 } else { 0 });
        index.set_timestamp_eof(eof);
        index.set_frame_id(id);
        index.set_encode_id(id);
        index.set_segment_num(part);
        index.set_type(encode_index::Type::FullHEVC);
        capnp::serialize::write_message_to_words(&msg)
    }

    #[test]
    fn other_devices_keep_the_driver_recording_preference() {
        let root = tempfile::tempdir().unwrap();
        let params = Params::open(root.path(), "d").unwrap();
        params.put_bool("RecordFront", false).unwrap();
        let mut encoder = Encoder::new(Stream::Driver, &params, DeviceType::Tizi).unwrap();
        let mut logger = Logger::new(root.path(), "route".into(), Vec::new());
        logger.next(1).unwrap();
        let outcome = encoder
            .handle(&mut logger, driver_frame(0, 1, 10, true))
            .unwrap();
        assert!(outcome.bytes > 0); // Retain the normal rlog/qlog index.
        assert!(encoder.writer.is_none() && encoder.driver_status.is_none());
        assert!(!logger.path().unwrap().join("dcamera.hevc").exists());
        logger.close(0, 20).unwrap();
    }

    #[test]
    fn driver_status_follows_disk_frames_across_pause_resume_and_rotation() {
        // Isolate the real service queue without changing other tests' environment.
        if std::env::var_os("LOGGERD_DRIVER_TEST_CHILD").is_none() {
            let queue = tempfile::Builder::new()
                .prefix("msgq_rust-probe-loggerd-")
                .tempdir_in("/dev/shm")
                .unwrap();
            let name = queue.path().file_name().unwrap().to_str().unwrap();
            let status = std::process::Command::new(std::env::current_exe().unwrap())
                .args(["--exact", "encoder::tests::driver_status_follows_disk_frames_across_pause_resume_and_rotation"])
                .env("OPENPILOT_PREFIX", name.strip_prefix("msgq_").unwrap())
                .env("LOGGERD_DRIVER_TEST_CHILD", "1")
                .env_remove("CEREAL_FAKE")
                .status().unwrap();
            assert!(status.success());
            return;
        }
        let root = tempfile::tempdir().unwrap();
        let params = Params::open(root.path(), "d").unwrap();
        params.put_bool("RecordFront", false).unwrap();
        let mut encoder = Encoder::new(Stream::Driver, &params, DeviceType::Mici).unwrap();
        let mut logger = Logger::new(root.path(), "route".into(), Vec::new());
        logger.next(1).unwrap();
        let file = logger.path().unwrap().join("dcamera.hevc");
        let service = openpilot_messaging::services::lookup("driverEncodeIdx").unwrap();
        let mut sub =
            openpilot_msgq::Subscriber::with_capacity(service.name, false, service.queue_size)
                .unwrap();
        assert!(sub.receive(Duration::ZERO).unwrap().is_none());

        encoder
            .handle(&mut logger, driver_frame(0, 1, 10, false))
            .unwrap();
        assert!(!file.exists());
        encoder
            .handle(&mut logger, driver_frame(0, 2, 20, true))
            .unwrap();
        encoder
            .handle(&mut logger, driver_frame(0, 3, 30, false))
            .unwrap();
        encoder
            .observe_car_state(&car_state(35, true, true))
            .unwrap();
        encoder
            .observe_car_state(&car_state(36, false, false))
            .unwrap();
        encoder
            .handle(&mut logger, driver_frame(0, 4, 40, true))
            .unwrap();
        encoder
            .observe_car_state(&car_state(60, true, false))
            .unwrap();
        encoder
            .handle(&mut logger, driver_frame(0, 5, 59, true))
            .unwrap();
        encoder
            .handle(&mut logger, driver_frame(0, 6, 60, false))
            .unwrap();
        encoder
            .handle(&mut logger, driver_frame(0, 7, 70, true))
            .unwrap();

        // A queued frame must not create a new file if paused before rotation.
        let queued = encoder
            .handle(&mut logger, driver_frame(1, 8, 80, true))
            .unwrap();
        assert_eq!(queued.part, Some(1));
        encoder
            .observe_car_state(&car_state(81, true, true))
            .unwrap();
        logger.next(82).unwrap();
        encoder.close().unwrap();
        assert_eq!(encoder.flush_current(&mut logger).unwrap(), 0);
        assert!(!logger.path().unwrap().join("dcamera.hevc").exists());
        assert_eq!(fs::read(file).unwrap(), [b'H', 2, 3, b'H', 7]);
        encoder
            .observe_car_state(&car_state(90, true, false))
            .unwrap();
        encoder
            .handle(&mut logger, driver_frame(1, 9, 90, true))
            .unwrap();
        encoder.close().unwrap();
        assert_eq!(
            fs::read(logger.path().unwrap().join("dcamera.hevc")).unwrap(),
            [b'H', 9]
        );
        logger.close(0, 100).unwrap();
        assert!(!params.get_bool("RecordFront").unwrap());

        for id in [2_u32, 3, 7, 9] {
            let bytes = sub.receive(Duration::ZERO).unwrap().unwrap();
            let msg = capnp::serialize::read_message_from_flat_slice(
                &mut bytes.as_slice(),
                Default::default(),
            )
            .unwrap();
            let event = msg.get_root::<event::Reader>().unwrap();
            assert!(event.get_valid());
            assert_eq!(event.get_log_mono_time(), 1_000 + u64::from(id));
            let event::DriverEncodeIdx(Ok(index)) = event.which().unwrap() else {
                panic!("expected driverEncodeIdx");
            };
            assert_eq!(index.get_frame_id(), id);
            assert_eq!(index.get_timestamp_eof(), 10 * u64::from(id));
        }
        assert!(sub.receive(Duration::ZERO).unwrap().is_none());
    }

    #[test]
    fn a_lite_never_records_or_waits_for_audio() {
        assert!(super::audio_wanted(true, false));
        assert!(!super::audio_wanted(true, true));
        assert!(!super::audio_wanted(false, false));
    }

    #[test]
    fn late_packets_do_not_rebase_an_encoder_but_a_restart_does() {
        let mut numbers = SegmentNumbers::default();
        assert_eq!(numbers.map(5, 6000, 100, 5), Some((5, false)));
        assert_eq!(numbers.map(5, 6001, 110, 6), Some((5, false)));
        assert_eq!(numbers.map(6, 6002, 120, 6), Some((6, false)));
        assert_eq!(numbers.map(5, 5999, 90, 6), None);
        assert_eq!(numbers.map(0, 1, 130, 6), Some((6, true)));
        assert_eq!(numbers.map(1, 1201, 140, 7), Some((7, false)));
    }
}
