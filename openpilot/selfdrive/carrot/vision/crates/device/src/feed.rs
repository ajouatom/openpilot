use std::io;

use ingest::files::{FilePaths, FileReader};
use ingest::{Brightness, Bus, Service, SnapshotBuilder};
use model::{Device, UiSnapshot};

use crate::system;

/// 메시지와 파일에서 오는 화면 값. 기기의 화면(`app/src/feed.rs`)과 같은 길이다. 읽기만 한다.
pub struct Feed {
    /// 버릴 때 꺼내서 자리를 돌려준다
    bus: Option<Bus>,
    /// 운전자 카메라에는 설정이 필요 없다
    files: Option<FileReader>,
    builder: SnapshotBuilder,
    panda_heard: bool,
}

impl Feed {
    pub fn open(device: Device, settings: bool) -> io::Result<Self> {
        let mut builder = SnapshotBuilder::new();
        builder.inputs_mut().device = device;
        let files = || FileReader::spawn(FilePaths::open(), ingest::now);
        Ok(Self {
            files: settings.then(files).transpose()?,
            bus: Some(Bus::open()?),
            builder,
            panda_heard: false,
        })
    }

    /// 쌓인 것을 모두 읽고 값을 정한다. `shown_ns`는 함께 갈 장면을 찍은 시각이다.
    pub fn snapshot(&mut self, shown_ns: Option<u64>) -> &UiSnapshot {
        let now = system::now_ns();
        if let Some(bus) = &mut self.bus {
            bus.drain(|service, bytes| {
                // 읽지 못한 메시지는 받지 않은 것이 되어 오래된 값으로 다뤄진다.
                let read = self.builder.apply(service, bytes, now).is_ok();
                self.panda_heard |= read && service == Service::PandaStates;
            });
        }
        if let Some(files) = &mut self.files {
            files.poll(self.builder.inputs_mut());
        }
        self.builder.inputs_mut().shown_ns = shown_ns;
        self.builder.snapshot(system::now_ns())
    }

    /// 마지막으로 정한 값.
    pub fn last(&self) -> &UiSnapshot {
        self.builder.last()
    }

    pub fn set_brightness(&mut self, brightness: Brightness) {
        self.builder.inputs_mut().brightness = Some(brightness);
    }

    /// 판다가 말한 시동. 아직 듣지 못했으면 없다.
    pub fn ignition(&self) -> Option<bool> {
        self.panda_heard.then_some(self.last().drive.ignition)
    }
}

impl Drop for Feed {
    fn drop(&mut self) {
        if let Some(bus) = self.bus.take() {
            bus.leave();
        }
    }
}
