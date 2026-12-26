use std::time::Duration;

use components::Eye;
use ingest::{Camera, CameraFrame, CameraStream};

/// 도로 카메라와 광각 카메라, 또는 운전자 카메라 하나.
pub struct Eyes {
    /// 도로나 운전자
    main: Camera,
    /// 광각을 쓰지 않는 기기와 설정이 많아 처음 필요할 때 연다
    wide: Option<Camera>,
    shown: Eye,
}

impl Eyes {
    pub fn open(main: CameraStream) -> Self {
        Self { main: Camera::open(main), wide: None, shown: Eye::Road }
    }

    /// 지금 보내는 영상의 카메라.
    pub fn shown(&self) -> Eye {
        self.shown
    }

    pub fn connected(&self, eye: Eye) -> bool {
        match eye {
            Eye::Road => self.main.connected(),
            Eye::Wide => self.wide.as_ref().is_some_and(Camera::connected),
        }
    }

    /// 새로 온 장면. 없으면 `wait`까지 기다린다. 이어진 카메라가 없으면 기다리지 않는다.
    /// `wanted`의 첫 장이 올 때까지는 보던 카메라의 것을 준다. 광각이 꺼진 차도 있다.
    pub fn look(&mut self, wanted: Eye, wait: Duration) -> Option<(Eye, CameraFrame<'_>)> {
        let wide = match wanted {
            Eye::Wide => Some(self.wide.get_or_insert_with(|| Camera::open(CameraStream::WideRoad))),
            Eye::Road => self.wide.as_mut(),
        };
        let (camera, other) = match (wanted, wide) {
            (Eye::Wide, Some(wide)) => (wide, Some(&mut self.main)),
            (_, wide) => (&mut self.main, wide),
        };
        let (before, wait) = match other.filter(|_| self.shown != wanted) {
            Some(other) => (other.receive(wait), Duration::ZERO),
            None => (None, wait),
        };
        if let Some(frame) = camera.receive(wait) {
            self.shown = wanted;
            return Some((wanted, frame));
        }
        before.map(|frame| (self.shown, frame))
    }
}
