//! 주행 기록을 이미지로 그리는 PC 도구.
//!
//! ```text
//! replay run   <기록 폴더>... [--out 폴더] [--every 초] [--device c3|c4] [--cpu] [--compare]
//! replay cases <케이스 폴더> [--only 이름]... [--tap x,y] [--out 폴더] [--cpu] [--compare]
//! ```

#![forbid(unsafe_code)]

use std::path::{Path, PathBuf};
use std::rc::Rc;
use std::time::{Duration, Instant};

use components::{Eye, Layer, Layers};
use model::Device;
use platform::egl::Offscreen;
use raster::cpu::Canvas;
use replay::studio::{Difference, Library, Studio, save_png};
use replay::{CameraFrame, Case, Recording, Result, Video};
use scene::Point;

const USAGE: &str = "replay run <기록 폴더>... [--out 폴더] [--every 초] [--device c3|c4] [--cpu] [--compare]
replay cases <케이스 폴더> [--only 이름]... [--tap x,y] [--out 폴더] [--cpu] [--compare]";

struct Options {
    folders: Vec<PathBuf>,
    out: Option<PathBuf>,
    every: f64,
    device: Device,
    only: Vec<String>,
    /// 마지막 장면 앞에서 눌렀다 뗄 자리(화면 px)
    tap: Option<Point>,
    /// CPU 로 그린 것을 저장한다
    cpu: bool,
    /// GPU 와 CPU 결과를 견준다
    compare: bool,
}

impl Options {
    fn read(mut args: impl Iterator<Item = String>) -> Result<Self> {
        let mut out = Self {
            folders: Vec::new(),
            out: None,
            every: 5.0,
            device: Device::C3,
            only: Vec::new(),
            tap: None,
            cpu: false,
            compare: false,
        };
        while let Some(arg) = args.next() {
            let mut value = || args.next().ok_or_else(|| format!("{arg} 뒤에 값이 없습니다"));
            match arg.as_str() {
                "--out" => out.out = Some(value()?.into()),
                "--every" => out.every = value()?.parse()?,
                "--only" => out.only.push(value()?),
                "--tap" => {
                    let text = value()?;
                    let (x, y) = text.split_once(',').ok_or("--tap 은 x,y 로 적습니다")?;
                    out.tap = Some(Point::new(x.parse()?, y.parse()?));
                }
                "--device" => {
                    out.device = match value()?.as_str() {
                        "c3" => Device::C3,
                        "c4" => Device::C4,
                        other => return Err(format!("없는 화면입니다: {other}").into()),
                    }
                }
                "--cpu" => out.cpu = true,
                "--compare" => out.compare = true,
                flag if flag.starts_with("--") => return Err(format!("모르는 옵션입니다: {flag}").into()),
                folder => out.folders.push(folder.into()),
            }
        }
        if out.folders.is_empty() { Err(USAGE.into()) } else { Ok(out) }
    }
}

fn main() -> Result<()> {
    let mut args = std::env::args().skip(1);
    let command = args.next().ok_or(USAGE)?;
    let options = Options::read(args)?;
    let library = Library::open(Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/../../assets")))?;
    let context = match Offscreen::new() {
        Ok(context) => Some(Rc::new(context)),
        Err(error) if options.cpu && !options.compare => {
            eprintln!("GPU 없이 그립니다: {error}");
            None
        }
        Err(error) => return Err(error.into()),
    };
    match command.as_str() {
        "run" => run(&options, &library, context.as_ref()),
        "cases" => cases(&options, &library, context.as_ref()),
        _ => Err(USAGE.into()),
    }
}

/// `name`이 들어 있는 폴더들. 폴더 안에 바로 있으면 그 폴더 하나다.
fn folders_with(folder: &Path, name: &str) -> Result<Vec<PathBuf>> {
    if folder.join(name).is_file() {
        return Ok(vec![folder.into()]);
    }
    let entries = std::fs::read_dir(folder).map_err(|error| format!("{}: {error}", folder.display()))?;
    let mut found: Vec<PathBuf> = entries
        .filter_map(|entry| Some(entry.ok()?.path()))
        .filter(|path| path.join(name).is_file())
        .collect();
    found.sort();
    if found.is_empty() {
        Err(format!("{}: {name} 이 없습니다", folder.display()).into())
    } else {
        Ok(found)
    }
}

/// 정한 화면을 칠해 `canvas`에 담는다. 견주는 중이면 차이도 돌려준다.
fn paint(
    options: &Options,
    studio: &mut Studio<'_>,
    camera: Option<&CameraFrame>,
    canvas: &mut Canvas,
    compare: bool,
) -> Result<Option<Difference>> {
    let mut other = Canvas::default();
    if options.cpu {
        studio.paint_cpu(camera, canvas);
        if compare {
            studio.paint_gpu(camera, &mut other)?;
        }
    } else {
        studio.paint_gpu(camera, canvas)?;
        if compare {
            studio.paint_cpu(camera, &mut other);
        }
    }
    if studio.missing() > 0 {
        return Err(format!("글자 판이 모자라 {}개가 빠졌습니다", studio.missing()).into());
    }
    Ok(compare.then(|| Difference::between(canvas, &other)))
}

fn describe(difference: &Difference) -> String {
    let Difference { mean, far, worst } = difference;
    let verdict = if difference.is_small() { "" } else { "  ← 한계를 넘음" };
    format!("GPU·CPU 차이 평균 {mean:.2}, 8 넘는 곳 {:.3}%, 최대 {worst}{verdict}", far * 100.0)
}

fn run(options: &Options, library: &Library, context: Option<&Rc<Offscreen>>) -> Result<()> {
    let mut total = 0;
    let mut large = 0;
    let mut count = 0;
    for root in &options.folders {
        for folder in folders_with(root, "replay.json")? {
            count += 1;
            // 경로 이름은 개인 정보라 순서로만 부른다.
            let label = format!("{count:02}");
            let (frames, exceeded) = run_one(options, library, context, &folder, &label)
                .map_err(|error| format!("{label}번째 기록: {error}"))?;
            total += frames;
            large += exceeded;
        }
    }
    println!("기록 {count}개, 화면 {total}장을 끝까지 그렸습니다");
    if large > 0 {
        Err(format!("GPU 와 CPU 가 한계보다 다른 화면이 {large}장입니다").into())
    } else {
        Ok(())
    }
}

fn run_one(
    options: &Options,
    library: &Library,
    context: Option<&Rc<Offscreen>>,
    folder: &Path,
    label: &str,
) -> Result<(usize, usize)> {
    let recording = Recording::load(folder.join("replay.json"))?;
    let movie = folder.join("video.mp4");
    let mut video = if movie.is_file() { Some(Video::open(&movie)?) } else { None };
    let mut camera: Option<CameraFrame> = None;
    let mut studio = Studio::new(library, context, options.device, "ko")?;
    let mut canvas = Canvas::default();
    let (mut composing, mut painting, mut exceeded) = (Duration::ZERO, Duration::ZERO, 0);
    let mut next = 0.0;
    for frame in &recording.frames {
        // 영상이 먼저 끝나면 마지막 장면을 둔다.
        if let Some(scene) = video.as_mut().and_then(Iterator::next) {
            camera = Some(scene?);
        }
        // 기록의 영상은 도로 카메라 하나뿐이라 광각을 쓸 장면도 이 카메라에 맞춘다.
        let eye = Eye::Road;
        let started = Instant::now();
        studio.compose(&frame.snapshot, frame.time, camera.as_ref().map(|_| eye), Layers::default());
        composing += started.elapsed();
        let sampled = frame.time >= next;
        let started = Instant::now();
        let difference =
            paint(options, &mut studio, camera.as_ref(), &mut canvas, options.compare && sampled)?;
        if difference.is_none() {
            painting += started.elapsed();
        }
        if !sampled {
            continue;
        }
        next = frame.time + options.every;
        if let Some(difference) = difference.filter(|difference| !difference.is_small()) {
            exceeded += 1;
            println!("{label} {:6.2}초  {}", frame.time, describe(&difference));
        }
        if let Some(out) = &options.out {
            std::fs::create_dir_all(out)?;
            save_png(&out.join(format!("{label}-{:05.1}.png", frame.time)), &canvas)?;
        }
    }
    let count = recording.frames.len();
    let each = |spent: Duration| spent.as_secs_f64() * 1000.0 / count.max(1) as f64;
    println!("{label}  {count}장  배치 {:.2} ms  칠하기 {:.1} ms (이 PC)", each(composing), each(painting));
    Ok((count, exceeded))
}

fn layers(case: &Case) -> Result<Layers> {
    let find = |names: &[String]| -> Result<Vec<Layer>> {
        let known = |name: &String| {
            Layer::from_name(name).ok_or_else(|| format!("없는 컴포넌트입니다: {name}").into())
        };
        names.iter().map(known).collect()
    };
    let shown = case.only.as_ref().map_or(Ok(Layers::default()), |only| find(only).map(Layers::only))?;
    Ok(shown.without(find(&case.hide)?))
}

fn cases(options: &Options, library: &Library, context: Option<&Rc<Offscreen>>) -> Result<()> {
    let mut large = 0;
    let mut count = 0;
    for root in &options.folders {
        for folder in folders_with(root, "case.json")? {
            let name = folder.file_name().unwrap_or_default().to_string_lossy().into_owned();
            if !options.only.is_empty() && !options.only.iter().any(|only| name.contains(only.as_str())) {
                continue;
            }
            let case = Case::load(folder.join("case.json"))?;
            let layers = layers(&case)?;
            let mut studio = Studio::new(library, context, case.device, &case.locale)?;
            for frame in &case.frames {
                let eye = Eye::wanted(&frame.snapshot, case.device, Eye::Road);
                studio.compose(&frame.snapshot, frame.time, case.camera.as_ref().map(|_| eye), layers);
            }
            if let (Some(at), Some(frame)) = (options.tap, case.frames.last()) {
                if let Some(action) = studio.tap(&frame.snapshot, at) {
                    println!("{name}: {action:?}");
                }
                let eye = Eye::wanted(&frame.snapshot, case.device, Eye::Road);
                studio.compose(&frame.snapshot, frame.time, case.camera.as_ref().map(|_| eye), layers);
            }
            let mut canvas = Canvas::default();
            let difference = paint(options, &mut studio, case.camera.as_ref(), &mut canvas, options.compare)?;
            let target = match &options.out {
                Some(out) => {
                    std::fs::create_dir_all(out)?;
                    out.join(format!("{name}.png"))
                }
                None => folder.join("native.png"),
            };
            save_png(&target, &canvas)?;
            count += 1;
            if let Some(difference) = difference {
                large += usize::from(!difference.is_small());
                println!("{name:32} {}", describe(&difference));
            }
        }
    }
    println!("케이스 {count}개를 그렸습니다");
    if large > 0 {
        Err(format!("GPU 와 CPU 가 한계보다 다른 케이스가 {large}개입니다").into())
    } else {
        Ok(())
    }
}
