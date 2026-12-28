use std::ffi::OsString;
use std::path::PathBuf;

use model::Device;

/// 무엇을 보낼지.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Subject {
    /// 도로나 광각 카메라와 화면 값
    Road,
    /// 운전자 카메라와 시동. 세워 두었을 때만 쓴다
    Driver,
}

#[derive(Debug, PartialEq)]
pub struct Options {
    pub socket: PathBuf,
    pub camera: Subject,
    /// 없으면 기기에게 묻는다
    pub device: Option<Device>,
}

impl Options {
    pub const USAGE: &str = "usage: carrot-vision --socket PATH --camera road|driver [--device c3|c4]";

    pub fn read(arguments: impl IntoIterator<Item = OsString>) -> Result<Self, &'static str> {
        let (mut socket, mut camera, mut device) = (None, None, None);
        let mut arguments = arguments.into_iter();
        while let Some(name) = arguments.next() {
            let value = arguments.next().ok_or(Self::USAGE)?;
            match (name.to_str(), value.to_str()) {
                (Some("--socket"), _) => socket = Some(value.into()),
                (Some("--camera"), Some("road")) => camera = Some(Subject::Road),
                (Some("--camera"), Some("driver")) => camera = Some(Subject::Driver),
                (Some("--device"), Some("c3")) => device = Some(Device::C3),
                (Some("--device"), Some("c4")) => device = Some(Device::C4),
                _ => return Err(Self::USAGE),
            }
        }
        Ok(Self { socket: socket.ok_or(Self::USAGE)?, camera: camera.ok_or(Self::USAGE)?, device })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn both_arguments_are_needed() {
        let read = |line: &str| Options::read(line.split_whitespace().map(OsString::from));
        let wanted = Options { socket: "/run/v".into(), camera: Subject::Driver, device: Some(Device::C4) };
        assert_eq!(read("--camera driver --socket /run/v --device c4"), Ok(wanted));
        for wrong in
            ["", "--socket /run/v", "--camera road", "--socket a --camera wide", "--socket a --camera"]
        {
            assert_eq!(read(wrong), Err(Options::USAGE), "{wrong}");
        }
    }
}
