//! 도로 카메라 장면. 기기의 카메라와 같은 NV12 로 다룬다.

use std::{
    fs,
    io::{self, Read},
    path::Path,
    process::{Child, ChildStdout, Command, Stdio},
};

use crate::Result;

/// NV12, full-range BT.601. 두 면 모두 줄 간격은 `width` 다.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CameraFrame {
    pub width: usize,
    pub height: usize,
    pub y: Vec<u8>,
    pub uv: Vec<u8>,
}

impl CameraFrame {
    /// 밝기 면 뒤에 색 면이 이어진 파일.
    pub fn load(path: impl AsRef<Path>, width: usize, height: usize) -> Result<Self> {
        let path = path.as_ref();
        let data = fs::read(path).map_err(|error| format!("{}: {error}", path.display()))?;
        if data.len() != nv12_len(width, height)? {
            return Err(format!("{}: {width}x{height} NV12 크기가 아닙니다", path.display()).into());
        }
        Ok(Self::split(data, width, height))
    }

    fn split(mut y: Vec<u8>, width: usize, height: usize) -> Self {
        let uv = y.split_off(width * height);
        Self { width, height, y, uv }
    }
}

/// 색 면은 가로세로 두 칸이 한 값을 나누므로 홀수 크기는 다루지 않는다.
fn nv12_len(width: usize, height: usize) -> Result<usize> {
    if width == 0 || height == 0 || !width.is_multiple_of(2) || !height.is_multiple_of(2) {
        return Err(format!("NV12 로 다룰 수 없는 크기입니다: {width}x{height}").into());
    }
    Ok(width * height * 3 / 2)
}

/// 주행 영상. ffmpeg 가 푼 장면을 앞에서부터 하나씩 준다.
pub struct Video {
    decoder: Child,
    scenes: ChildStdout,
    width: usize,
    height: usize,
    finished: bool,
}

impl Video {
    pub fn open(path: impl AsRef<Path>) -> Result<Self> {
        let path = path.as_ref();
        let (width, height) = probe_size(path)?;
        nv12_len(width, height)?;
        let mut decoder = Command::new("ffmpeg")
            .args(["-v", "error", "-nostdin", "-i"])
            .arg(path)
            .args(["-an", "-vf", "scale=out_range=full:out_color_matrix=bt601"])
            .args(["-pix_fmt", "nv12", "-f", "rawvideo", "-"])
            .stdin(Stdio::null())
            .stdout(Stdio::piped())
            .spawn()
            .map_err(|error| format!("ffmpeg 를 실행할 수 없습니다: {error}"))?;
        let scenes = decoder.stdout.take().ok_or("ffmpeg 출력을 열 수 없습니다")?;
        Ok(Self { decoder, scenes, width, height, finished: false })
    }

    pub fn size(&self) -> (usize, usize) {
        (self.width, self.height)
    }

    fn read_scene(&mut self) -> Result<Option<CameraFrame>> {
        let len = nv12_len(self.width, self.height)?;
        let mut data = Vec::with_capacity(len);
        self.scenes.by_ref().take(len as u64).read_to_end(&mut data)?;
        if data.len() == len {
            return Ok(Some(CameraFrame::split(data, self.width, self.height)));
        }
        let status = self.decoder.wait()?;
        if data.is_empty() && status.success() {
            return Ok(None);
        }
        Err(format!("영상을 끝까지 읽지 못했습니다: ffmpeg {status}").into())
    }
}

impl Iterator for Video {
    type Item = Result<CameraFrame>;

    fn next(&mut self) -> Option<Self::Item> {
        if self.finished {
            return None;
        }
        let scene = self.read_scene().transpose();
        self.finished = !matches!(scene, Some(Ok(_)));
        scene
    }
}

impl Drop for Video {
    fn drop(&mut self) {
        // 이미 끝난 자식이면 kill 은 실패해도 된다. wait 는 좀비를 남기지 않으려고 부른다.
        let _: io::Result<()> = self.decoder.kill();
        let _: io::Result<_> = self.decoder.wait();
    }
}

fn probe_size(path: &Path) -> Result<(usize, usize)> {
    let output = Command::new("ffprobe")
        .args(["-v", "error", "-select_streams", "v:0", "-show_entries", "stream=width,height"])
        .args(["-of", "csv=p=0:s=x", "-i"])
        .arg(path)
        .stderr(Stdio::inherit())
        .output()
        .map_err(|error| format!("ffprobe 를 실행할 수 없습니다: {error}"))?;
    let text = String::from_utf8_lossy(&output.stdout);
    let size = text.trim().split_once('x').and_then(|(w, h)| Some((w.parse().ok()?, h.parse().ok()?)));
    size.ok_or_else(|| format!("{}: 영상 크기를 알 수 없습니다", path.display()).into())
}
