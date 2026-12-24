//! 그리는 스레드로 들어오는 것: 메시지, 카메라, 파일 값.

use std::time::Duration;

use components::Eye;
use ingest::files::{FilePaths, FileReader};
use ingest::{Bus, Camera, CameraFrame, CameraStream, Service, SnapshotBuilder};
use model::{Device, ImpactFeedback, UiSnapshot};
use platform::clock;

use crate::Failure;
use crate::output::Video;

/// 카메라 장면도 주행 모델도 20 Hz 로 온다. 끊겨도 이만큼 뒤에는 그려서 경고가 늦지 않게 한다.
pub const TIMEOUT: Duration = Duration::from_millis(100);

pub struct Feed {
    bus: Bus,
    files: FileReader,
    builder: SnapshotBuilder,
}

impl Feed {
    pub fn open(device: Device) -> Result<Self, Failure> {
        let mut builder = SnapshotBuilder::new();
        builder.inputs_mut().device = device;
        Ok(Self {
            bus: Bus::open().map_err(|error| Failure::Messages.because(format_args!("{error:?}")))?,
            files: FileReader::spawn(FilePaths::open(), ingest::now)
                .map_err(|error| Failure::Thread.because(error))?,
            builder,
        })
    }

    /// 다음 주행 모델까지 기다렸다가 쌓인 것을 모두 읽는다.
    pub fn follow(&mut self) {
        self.bus.wait(Service::ModelV2, TIMEOUT);
        self.gather();
    }

    /// 쌓인 것을 모두 읽는다. 기다리지 않는다.
    pub fn gather(&mut self) {
        let now = clock::monotonic_ns();
        // 읽지 못한 메시지는 받지 않은 것이 되어 오래된 값으로 다뤄진다.
        self.bus.drain(|service, bytes| drop(self.builder.apply(service, bytes, now)));
        self.files.poll(self.builder.inputs_mut());
    }

    pub fn snapshot(&mut self) -> &UiSnapshot {
        self.builder.snapshot(clock::monotonic_ns())
    }

    /// 마지막으로 정한 값. 새로 받은 것은 아직 들어 있지 않다.
    pub fn last(&self) -> &UiSnapshot {
        self.builder.last()
    }

    /// 움직임이 따르는 시각(초).
    pub fn time(&self) -> f64 {
        clock::monotonic_s()
    }

    /// 충격 안내를 띄운 쪽에 답한다. 파일 쓰기는 다른 스레드가 한다.
    pub fn reply(&self, feedback: ImpactFeedback) {
        self.files.reply(feedback);
    }

    pub fn set_sky(&mut self, sky: f32) {
        self.builder.inputs_mut().sky = Some(sky);
    }

    /// 화면에 깔 장면을 찍은 시각. 도로 위 선을 여기에 맞춘다.
    pub fn set_shown(&mut self, shown_ns: Option<u64>) {
        self.builder.inputs_mut().shown_ns = shown_ns;
    }
}

/// 도로 카메라와 광각 카메라. 바라는 쪽의 첫 장이 올 때까지 보던 것을 둔다.
pub struct Eyes {
    road: Camera,
    /// 광각을 쓰지 않는 기기와 설정이 많아 처음 필요할 때 연다
    wide: Option<Camera>,
    /// 지금 깔린 영상
    shown: Option<Eye>,
}

impl Eyes {
    pub fn open() -> Self {
        Self { road: Camera::open(CameraStream::Road), wide: None, shown: None }
    }

    /// 보던 카메라가 이어져 있어 다음 장면을 기다릴 수 있다.
    pub fn linked(&self) -> bool {
        match self.shown {
            Some(Eye::Wide) => self.wide.as_ref().is_some_and(Camera::connected),
            Some(Eye::Road) | None => self.road.connected(),
        }
    }

    /// 지금 깔 영상의 카메라와, 새로 왔으면 그 장면. 새 장면이 없으면 `wait`까지 기다린다.
    pub fn look(
        &mut self,
        now: &UiSnapshot,
        device: Device,
        wait: Duration,
    ) -> (Option<Eye>, Option<CameraFrame<'_>>) {
        let shown = self.shown.unwrap_or(Eye::Road);
        let wanted = Eye::wanted(now, device, shown);
        let wide = match wanted {
            Eye::Wide => Some(self.wide.get_or_insert_with(|| Camera::open(CameraStream::WideRoad))),
            Eye::Road => self.wide.as_mut(),
        };
        let (camera, other) = match (wanted, wide) {
            (Eye::Wide, Some(wide)) => (wide, Some(&mut self.road)),
            (_, wide) => (&mut self.road, wide),
        };
        // 바라는 카메라가 아직 없을 수 있어(광각이 꺼진 차도 있다) 바뀔 때까지는 보던 것을 기다린다.
        let (before, wait) = match other.filter(|_| shown != wanted) {
            Some(other) => (other.receive(wait), Duration::ZERO),
            None => (None, wait),
        };
        if let Some(frame) = camera.receive(wait) {
            self.shown = Some(wanted);
            return (self.shown, Some(frame));
        }
        if before.is_some() {
            self.shown = Some(shown);
        }
        (self.shown, before)
    }

    /// 화면을 놓는다. 연결은 두고 깔린 영상만 잊는다. 다시 그릴 때는 새로 온 장면부터 깐다.
    pub fn close(&mut self) {
        self.shown = None;
    }

    /// [`look`](Self::look)의 결과를 그리는 쪽에 넘기는 모양으로.
    pub fn video(shown: Option<Eye>, frame: Option<CameraFrame<'_>>) -> Video<'_> {
        match (shown, frame) {
            (None, _) => Video::None,
            (Some(_), None) => Video::Same,
            (Some(Eye::Road), Some(frame)) => Video::New(CameraStream::Road, frame),
            (Some(Eye::Wide), Some(frame)) => Video::New(CameraStream::WideRoad, frame),
        }
    }
}

/// 영상 위쪽의 평균 밝기 0 ~ 1. 위쪽 글자 뒤가 얼마나 하얀지 알려 준다.
pub fn sky_brightness(luma: &[u8], width: usize, height: usize, stride: usize) -> Option<f32> {
    const COLUMNS: usize = 24;
    const ROWS: usize = 8;
    let mut total = 0;
    for row in 0..ROWS {
        // 위쪽 1/4 에서 고르게 고른다.
        let y = height * (row * 2 + 1) / (ROWS * 8);
        for column in 0..COLUMNS {
            let x = width * (column * 2 + 1) / (COLUMNS * 2);
            total += u32::from(*luma.get(y * stride + x)?);
        }
    }
    Some(total as f32 / (COLUMNS * ROWS * 255) as f32)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_the_top_of_the_picture_counts() {
        let (width, height, stride) = (64, 40, 80);
        let mut luma = vec![0; stride * height];
        luma[..stride * height / 4].fill(255);
        assert_eq!(sky_brightness(&luma, width, height, stride), Some(1.0));
        assert_eq!(sky_brightness(&luma[..stride], width, height, stride), None);
    }
}
