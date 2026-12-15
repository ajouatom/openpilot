//! CcncVision messages for the map, and the side view geometry built off the map's thread.

use std::sync::mpsc::{self, Receiver, Sender};

use ccnc_map::pipeline::Pipeline;
use ccnc_map::vision::{
    Box, Calib, Frame, FrameView, FrontBox, Geometry, KindResult, KindView, Side,
};
use ccnc_vision_msg::{Status, View};

/// What a CcncVision Event holds for the map.
pub struct Message {
    /// The Event's logMonoTime.
    pub stamp: u64,
    /// A wide camera frame result.
    pub frame: Option<Frame>,
    /// The frame time of a road camera frame.
    pub front_frame: Option<u64>,
    front_boxes: Vec<FrontBox>,
    /// Classifier answers for boxes of earlier frames.
    pub kinds: Vec<KindResult>,
    /// rpyCalib, wideFromDeviceEuler, height of the message.
    pub calibration: [f32; 7],
}

impl Message {
    pub fn observe_front(&self, pipeline: &mut Pipeline) {
        pipeline.kinds(self.stamp, &self.kinds, &self.calibration);
        if let Some(time) = self.front_frame {
            pipeline.front_frame(time, &self.calibration, &self.front_boxes);
        }
    }
}

/// A CcncVision Event. A frame's time is `frameMonoTime`, on liveTracks' clock; `timestampSof` (the camera's
/// CLOCK_BOOTTIME) is not used.
pub fn message(bytes: &[u8]) -> Option<Message> {
    let (stamp, out) = ccnc_vision_msg::decode(bytes)?;
    let c = out.calibration;
    let [a, b, d] = c.rpy_calib;
    let [e, f, g] = c.wide_from_device_euler;
    let calibration = [a, b, d, e, f, g, c.height];
    let view = match (out.status, out.view) {
        (Status::Frame, View::SideL) => Some(FrameView::Side(Side::Left)),
        (Status::Frame, View::SideR) => Some(FrameView::Side(Side::Right)),
        (Status::Frame, View::Full) => Some(FrameView::Raw),
        _ => None,
    };
    let detection = |b: &ccnc_vision_msg::VisionBox| Box {
        xyxy: b.xyxy.map(f64::from),
        confidence: f64::from(b.confidence),
        class_id: b.class_id,
    };
    let frame = view.map(|view| Frame {
        time_ns: out.frame_mono_time,
        view,
        calibration,
        boxes: out.boxes.iter().map(detection).collect(),
    });
    let kinds = out
        .kinds
        .iter()
        .filter_map(|k| {
            let view = match k.view {
                View::CropFront => KindView::Front,
                View::SideL => KindView::Side(Side::Left),
                View::SideR => KindView::Side(Side::Right),
                View::Full => return None,
            };
            Some(KindResult {
                time_ns: k.frame_mono_time,
                view,
                xyxy: k.xyxy.map(f64::from),
                kind: k.kind,
                prob: f64::from(k.prob),
            })
        })
        .collect();
    let front_frame =
        (out.status == Status::Frame && out.view == View::CropFront).then_some(out.frame_mono_time);
    let front_boxes = if front_frame.is_some() {
        out.boxes
            .iter()
            .map(|b| FrontBox {
                detection: detection(b),
                cut: b.cut,
            })
            .collect()
    } else {
        Vec::new()
    };
    Some(Message {
        stamp,
        frame,
        front_frame,
        front_boxes,
        kinds,
        calibration,
    })
}

/// A wide camera frame result with the Event's logMonoTime.
#[cfg(test)]
pub fn frame(bytes: &[u8]) -> Option<(u64, Frame)> {
    let message = message(bytes)?;
    Some((message.stamp, message.frame?))
}

/// Builds `Geometry` (about 50 ms on M8) on its own thread, as a normal thread at nice 19: the map's SCHED_FIFO
/// thread and the real-time processes on its core never wait for it. Not SCHED_IDLE, which can wait without end
/// on a busy core.
pub struct Builder {
    requests: Sender<Calib>,
    built: Receiver<(Geometry, std::time::Duration)>,
    asked: Option<Calib>,
}

impl Builder {
    pub fn start() -> std::io::Result<Self> {
        let (requests, wanted) = mpsc::channel::<Calib>();
        let (done, built) = mpsc::channel();
        std::thread::Builder::new()
            .name("mapd-vision".into())
            .spawn(move || {
                // The main thread may already be SCHED_FIFO; this thread leaves it and takes nice 19.
                let normal = libc::sched_param { sched_priority: 0 };
                let tid = unsafe { libc::gettid() } as libc::id_t;
                if unsafe { libc::sched_setscheduler(0, libc::SCHED_OTHER, &normal) } != 0
                    || unsafe { libc::setpriority(libc::PRIO_PROCESS, tid, 19) } != 0
                {
                    eprintln!(
                        "ccnc_mapd: side view geometry thread keeps its priority: {}",
                        std::io::Error::last_os_error()
                    );
                }
                for calib in wanted {
                    let start = std::time::Instant::now();
                    let geometry = Geometry::build(&calib);
                    if done.send((geometry, start.elapsed())).is_err() {
                        break;
                    }
                }
            })?;
        Ok(Self {
            requests,
            built,
            asked: None,
        })
    }

    /// Ask once per calibration; frames until it is built are not used.
    pub fn request(&mut self, calib: Calib) {
        if self.asked != Some(calib) && self.requests.send(calib).is_ok() {
            self.asked = Some(calib);
        }
    }

    pub fn take(&self) -> Option<Geometry> {
        let (geometry, took) = self.built.try_iter().last()?;
        eprintln!(
            "ccnc_mapd: side view geometry built in {:.1} ms",
            took.as_secs_f64() * 1e3
        );
        Some(geometry)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ccnc_map::vision::{Context, Skipped, Vision};
    use ccnc_map::world::PoseAt;
    use ccnc_vision_msg::{Calibration, VisionOut};

    fn message(status: Status, view: View, sof: u64, frame_mono_time: u64) -> VisionOut {
        VisionOut {
            status,
            frame_id: 9,
            timestamp_sof: sof,
            frame_mono_time,
            view,
            processing_ms: 40.,
            night_corrected: false,
            calibration: Calibration {
                rpy_calib: [0., -0.0106, 0.004],
                wide_from_device_euler: [0., -0.0098, -0.018],
                height: 1.22,
            },
            boxes: Vec::new(),
            kinds: Vec::new(),
        }
    }

    #[test]
    fn kind_values_are_the_map_values() {
        use ccnc_map::vision::kind;
        assert_eq!(
            [
                ccnc_vision_msg::KIND_CAR,
                ccnc_vision_msg::KIND_TRUCK,
                ccnc_vision_msg::KIND_BUS
            ],
            [kind::KIND_CAR, kind::KIND_TRUCK, kind::KIND_BUS]
        );
    }

    #[test]
    fn answers_come_with_any_status() {
        let answer = |view| ccnc_vision_msg::KindResult {
            frame_mono_time: 5,
            view,
            xyxy: [1., 2., 3., 4.],
            kind: 2,
            prob: 0.75,
        };
        let mut out = message(Status::Resting, View::SideL, 0, 0);
        out.kinds = vec![
            answer(View::CropFront),
            answer(View::Full),
            answer(View::SideR),
        ];
        let read = super::message(&ccnc_vision_msg::encode(&out, 9)).unwrap();
        assert!(read.frame.is_none());
        let want = |view| KindResult {
            time_ns: 5,
            view,
            xyxy: [1., 2., 3., 4.],
            kind: 2,
            prob: 0.75,
        };
        assert_eq!(
            read.kinds,
            [want(KindView::Front), want(KindView::Side(Side::Right))],
            "no answers for the wide frame"
        );
        let front = super::message(&ccnc_vision_msg::encode(
            &message(Status::Frame, View::CropFront, 5, 5),
            9,
        ))
        .unwrap();
        assert!(
            front.frame.is_none(),
            "road camera boxes are not wide camera results"
        );
    }

    #[test]
    fn night_road_frames_and_their_answers_count_as_by_day() {
        // ccnc_visiond detects night road frames through CLAHE (item 80): the frame still counts for the map's asks
        // and rechecks, and its answers are tied like day answers.
        let mut night = message(Status::Frame, View::CropFront, 5, 5);
        night.night_corrected = true;
        let read = super::message(&ccnc_vision_msg::encode(&night, 9)).unwrap();
        assert_eq!(read.front_frame, Some(5));
        let mut answers = message(Status::Kinds, View::CropFront, 0, 0);
        answers.kinds = vec![ccnc_vision_msg::KindResult {
            frame_mono_time: 5,
            view: View::CropFront,
            xyxy: [1., 2., 3., 4.],
            kind: 3,
            prob: 0.75,
        }];
        let read = super::message(&ccnc_vision_msg::encode(&answers, 9)).unwrap();
        assert_eq!(
            read.kinds,
            [KindResult {
                time_ns: 5,
                view: KindView::Front,
                xyxy: [1., 2., 3., 4.],
                kind: 3,
                prob: 0.75
            }]
        );
    }

    #[test]
    fn status_messages_are_not_frames() {
        let resting = ccnc_vision_msg::encode(&message(Status::Resting, View::SideL, 0, 0), 1);
        assert!(frame(&resting).is_none());
        let cropped = ccnc_vision_msg::encode(&message(Status::Frame, View::CropFront, 5, 5), 1);
        assert!(frame(&cropped).is_none());
        let raw = ccnc_vision_msg::encode(&message(Status::Frame, View::Full, 5, 5), 1);
        assert_eq!(frame(&raw).unwrap().1.view, FrameView::Raw);
    }

    #[test]
    fn camera_clock_apart_from_the_map_clock() {
        // The camera's CLOCK_BOOTTIME runs an hour ahead (a suspended device). Only frameMonoTime counts: read on
        // the camera clock, every result would be an hour old or in the future.
        let hour = 3_600_000_000_000;
        let mut vision = Vision::default();
        let context = Context {
            v_ego: 0.,
            tracks: &[],
            lprob: None,
            slots: Default::default(),
            guard: true,
        };
        let mut decide = |frame_mono: u64, published: u64| {
            let bytes = ccnc_vision_msg::encode(
                &message(Status::Frame, View::SideL, frame_mono + hour, frame_mono),
                published,
            );
            let (stamp, frame) = frame(&bytes).unwrap();
            assert_eq!((stamp, frame.time_ns), (published, frame_mono));
            let arrival = stamp as f64 * 1e-9;
            match vision.frame(&frame, arrival, &context, PoseAt::default()) {
                Err(Skipped::NeedsGeometry(calib)) => {
                    vision.set_geometry(Geometry::build(&calib));
                    vision
                        .frame(&frame, arrival, &context, PoseAt::default())
                        .map(|_| ())
                }
                other => other.map(|_| ()),
            }
        };
        assert_eq!(decide(2_000_000_000, 2_400_000_000), Ok(()));
        assert_eq!(
            decide(2_000_000_000, 4_999_000_000),
            Ok(()),
            "3.0 s late is still used"
        );
        assert_eq!(decide(2_000_000_000, 5_000_000_100), Err(Skipped::Late));
        assert_eq!(
            decide(2_000_000_000, 1_999_000_000),
            Err(Skipped::Late),
            "published before its frame"
        );
    }
}
