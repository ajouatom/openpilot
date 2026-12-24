//! 시험에 쓰는 진짜 H.264. ffmpeg 이 만든 무늬라 저장소에 영상을 두지 않는다.

use std::fs;
use std::path::{Path, PathBuf};
use std::process::{Command, Output};

pub const SIZE: [u32; 2] = [320, 160];
/// 혼자 풀리는 장이 오는 간격
pub const GROUP: usize = 20;

/// 시험이 끝나면 지워지는 폴더.
pub struct Folder(pub PathBuf);

impl Folder {
    pub fn new(name: &str) -> Self {
        let path = std::env::temp_dir().join(format!("recorder-{name}-{}", std::process::id()));
        fs::create_dir_all(&path).unwrap();
        Self(path)
    }

    /// 안에 있는 mp4. 이름 차례다
    pub fn videos(&self) -> Vec<PathBuf> {
        let all = fs::read_dir(&self.0).unwrap().map(|entry| entry.unwrap().path());
        let mut found: Vec<_> =
            all.filter(|path| path.extension().is_some_and(|kind| kind == "mp4")).collect();
        found.sort_by_key(|path| (path.file_stem().unwrap().len(), path.clone()));
        found
    }
}

impl Drop for Folder {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

pub fn run(program: &str, arguments: &[&str]) -> Output {
    Command::new(program).args(arguments).output().expect("시험에는 ffmpeg 이 필요하다")
}

/// 조금이라도 불평하면 실패로 본다.
fn output(program: &str, arguments: &[&str]) -> String {
    let done = run(program, arguments);
    let complaints = String::from_utf8_lossy(&done.stderr);
    assert!(done.status.success() && complaints.is_empty(), "{program} {arguments:?}: {complaints}");
    String::from_utf8(done.stdout).unwrap()
}

/// 압축한 장들. 첫 장 앞에 SPS 와 PPS 가 있다.
pub fn stream(folder: &Path, frames: usize) -> Vec<Vec<u8>> {
    let path = folder.join("source.h264");
    let (source, frames) = (format!("testsrc=size={}x{}:rate=20", SIZE[0], SIZE[1]), frames.to_string());
    let (group, path) = (GROUP.to_string(), path.to_str().unwrap());
    // 장마다 앞에 경계 표시(AUD)를 넣어 나눌 수 있게 한다.
    let encode = ["-c:v", "libx264", "-pix_fmt", "yuv420p", "-profile:v", "high", "-bf", "0"];
    let group =
        ["-g", &group, "-keyint_min", &group, "-sc_threshold", "0", "-x264-params", "aud=1:threads=1"];
    let mut arguments = vec!["-v", "error", "-y", "-f", "lavfi", "-i", &source, "-frames:v", &frames];
    arguments.extend(encode.iter().chain(&group).chain(&["-f", "h264", path]));
    output("ffmpeg", &arguments);
    let bytes = fs::read(path).unwrap();
    let mark = [0, 0, 0, 1, 9];
    let starts: Vec<_> = (0..bytes.len()).filter(|at| bytes[*at..].starts_with(&mark)).collect();
    let ends = starts.iter().skip(1).copied().chain([bytes.len()]);
    starts.iter().zip(ends).map(|(start, end)| bytes[*start..end].to_vec()).collect()
}

/// 파일을 끝까지 풀어 보고, 장마다의 시각(초)과 머문 시간을 준다.
pub fn times(path: &Path) -> Vec<[f64; 2]> {
    let path = path.to_str().unwrap();
    output("ffmpeg", &["-v", "error", "-xerror", "-i", path, "-f", "null", "-"]);
    let entries = ["-show_entries", "packet=pts_time,duration_time", "-of", "csv=p=0", path];
    let found = output("ffprobe", &[&["-v", "error"][..], &entries].concat());
    let number = |text: &str| text.parse::<f64>().unwrap();
    found.lines().map(|line| line.split_once(',').unwrap()).map(|(a, b)| [number(a), number(b)]).collect()
}

/// 푼 그림의 수와 파일이 말하는 것들.
pub fn describe(path: &Path) -> String {
    let what = "stream=codec_name,profile,width,height,color_space,color_range,nb_read_frames";
    let path = path.to_str().unwrap();
    let line = output(
        "ffprobe",
        &["-v", "error", "-count_frames", "-show_entries", what, "-of", "default=nw=1:nk=1", path],
    );
    line.split_whitespace().collect::<Vec<_>>().join(" ")
}
