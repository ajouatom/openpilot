use crate::config::{Camera, Mode, Quality, Settings};
use serde::Serialize;

#[derive(Clone, Copy, Debug, Serialize)]
pub struct Recording {
    pub road: bool,
    pub wide: bool,
    pub front: bool,
    pub audio: bool,
}
#[derive(Clone, Debug, Serialize)]
pub struct EncoderInfo {
    pub publish: &'static str,
    pub thumbnail: Option<&'static str>,
    pub filename: Option<&'static str>,
    pub record: bool,
    pub include_audio: bool,
    pub width: i32,
    pub height: i32,
    pub fps: i32,
    pub quality: Quality,
    #[serde(skip_serializing)]
    pub web_h264: bool,
}
impl EncoderInfo {
    pub fn dimensions(&self, width: i32, height: i32, settings: Settings) -> (i32, i32) {
        let select = |configured, fallback, input| {
            if configured > 0 {
                configured
            } else if fallback > 0 {
                fallback
            } else {
                input
            }
        };
        (
            select(settings.width, self.width, width),
            select(settings.height, self.height, height),
        )
    }
}
#[derive(Clone, Debug, Serialize)]
pub struct CameraInfo {
    pub thread: &'static str,
    pub camera: Camera,
    pub encoders: Vec<EncoderInfo>,
}

pub fn cameras(mode: Mode, recording: Recording) -> Vec<CameraInfo> {
    mode.cameras()
        .iter()
        .map(|&camera| {
            let thread = match (mode, camera) {
                (Mode::CarrotVision, Camera::Road) => "carrot_vision_road_encoder",
                (Mode::CarrotVision, Camera::Driver) => "carrot_vision_driver_encoder",
                (Mode::CarrotVision, Camera::WideRoad) => "carrot_vision_wide_encoder",
                (_, Camera::Road) => "road_cam_encoder",
                (_, Camera::Driver) => "driver_cam_encoder",
                (_, Camera::WideRoad) => "wide_road_cam_encoder",
            };
            let (publish, quality) = match (mode, camera) {
                (Mode::Main, Camera::Road) => ("roadEncodeData", Quality::Main),
                (Mode::Main, Camera::Driver) => ("driverEncodeData", Quality::Main),
                (Mode::Main, Camera::WideRoad) => ("wideRoadEncodeData", Quality::Main),
                (Mode::Stream | Mode::CarrotVision, Camera::Road) => {
                    ("livestreamRoadEncodeData", Quality::Stream)
                }
                (Mode::Stream | Mode::CarrotVision, Camera::Driver) => {
                    ("livestreamDriverEncodeData", Quality::Stream)
                }
                (Mode::Stream | Mode::CarrotVision, Camera::WideRoad) => {
                    ("livestreamWideRoadEncodeData", Quality::Stream)
                }
            };
            let mut info = encoder(publish, quality);
            info.web_h264 = publish == "livestreamRoadEncodeData" || mode == Mode::CarrotVision;
            if mode == Mode::Main {
                let (filename, record) = match camera {
                    Camera::Road => ("fcamera.hevc", recording.road),
                    Camera::Driver => ("dcamera.hevc", recording.front),
                    Camera::WideRoad => ("ecamera.hevc", recording.wide),
                };
                info.filename = Some(filename);
                info.record = record;
                if camera == Camera::Road {
                    info.thumbnail = Some("thumbnail");
                }
            }
            let mut encoders = vec![info];
            if mode == Mode::Main && camera == Camera::Road {
                let mut qcam = encoder("qRoadEncodeData", Quality::Qcam);
                qcam.filename = Some("qcamera.ts");
                qcam.record = true;
                qcam.include_audio = recording.audio;
                qcam.width = 526;
                qcam.height = 330;
                encoders.push(qcam);
            }
            CameraInfo {
                thread,
                camera,
                encoders,
            }
        })
        .collect()
}
fn encoder(publish: &'static str, quality: Quality) -> EncoderInfo {
    EncoderInfo {
        publish,
        thumbnail: None,
        filename: None,
        record: false,
        include_audio: false,
        width: -1,
        height: -1,
        fps: 20,
        quality,
        web_h264: false,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn normal_recording_and_generic_stream_profiles_are_unchanged() {
        let recording = Recording {
            road: true,
            wide: true,
            front: true,
            audio: true,
        };
        let main = cameras(Mode::Main, recording);
        let filenames: Vec<_> = main
            .iter()
            .flat_map(|camera| &camera.encoders)
            .map(|encoder| {
                assert!(encoder.record && !encoder.web_h264);
                encoder.filename
            })
            .collect();
        assert_eq!(
            filenames,
            [
                Some("fcamera.hevc"),
                Some("qcamera.ts"),
                Some("dcamera.hevc"),
                Some("ecamera.hevc")
            ]
        );
        let stream = cameras(Mode::Stream, recording);
        assert_eq!(stream.len(), 3);
        for camera in stream {
            assert_eq!(camera.encoders.len(), 1);
            assert!(!camera.encoders[0].record);
            assert_eq!(camera.encoders[0].web_h264, camera.camera == Camera::Road);
        }
    }

    #[test]
    fn carrot_vision_profiles_match_the_requested_camera() {
        let recording = Recording {
            road: false,
            wide: false,
            front: false,
            audio: false,
        };
        let profiles = cameras(Mode::CarrotVision, recording);
        for (selection, camera, endpoint) in [
            (None, Camera::Road, "livestreamRoadEncodeData"),
            (
                Some(b"road".as_slice()),
                Camera::Road,
                "livestreamRoadEncodeData",
            ),
            (
                Some(b"wideRoad".as_slice()),
                Camera::WideRoad,
                "livestreamWideRoadEncodeData",
            ),
            (
                Some(b"driver".as_slice()),
                Camera::Driver,
                "livestreamDriverEncodeData",
            ),
        ] {
            assert_eq!(Camera::carrot_vision(selection), camera);
            let profile = profiles
                .iter()
                .find(|profile| profile.camera == camera)
                .unwrap();
            assert_eq!(profile.encoders.len(), 1);
            let encoder = &profile.encoders[0];
            assert_eq!(encoder.publish, endpoint);
            assert!(encoder.web_h264);
            assert!(!encoder.record);
        }
        assert_eq!(Camera::carrot_vision(Some(b"unknown")), Camera::Road);
        assert_eq!(Camera::carrot_vision(Some(b"")), Camera::Road);
        assert_eq!(profiles.len(), 3);
    }
}
