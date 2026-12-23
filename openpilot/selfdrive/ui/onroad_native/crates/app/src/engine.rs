//! 그리는 스레드의 한 바퀴: 모델을 기다리고, 값을 정하고, 화면을 만들어 내보낸다.

use std::os::fd::RawFd;
use std::path::Path;
use std::time::{Duration, Instant};

use components::{Action, Eye, Frame, Layers, Press, Screen};
use platform::color::{self, Correction};
use platform::touch::Phase;
use raster::Assets;
use scene::{Fonts, Point, Scene};

use crate::Failure;
use crate::app::Options;
use crate::feed::{Eyes, Feed, sky_brightness};
use crate::output::Output;
use crate::session::{Desk, Event, Wanted};
use crate::stats::Stats;

/// 하늘 밝기는 천천히 바뀐다. 카메라 장면 이만큼마다 한 번 잰다.
const SKY_EVERY: u32 = 10;

/// 처음 화면을 쥐기 전에는 메시지도 열지 않는다. 이만큼 쉬며 부르기를 기다린다.
const IDLE: Duration = Duration::from_millis(20);

pub fn run(desk: &Desk, options: &Options) -> Result<(), Failure> {
    let library = Library::open(options)?;
    let mut feed: Option<Feed> = None;
    let mut display: Option<Display<'_>> = None;
    let mut holding = false;
    loop {
        match desk.wanted() {
            Wanted::Stop => {
                // 버려질 때도 돌려주지만, 실패를 알리려면 여기서 해야 한다.
                return display.as_mut().map_or(Ok(()), Display::release);
            }
            Wanted::Rest => {
                if let Some(display) = display.as_mut().filter(|_| holding) {
                    display.release()?;
                    holding = false;
                }
                desk.resting();
                // 다시 그릴 때 낡은 값에서 시작하지 않도록 메시지는 계속 받는다.
                match &mut feed {
                    Some(feed) => drop(feed.follow()),
                    None => std::thread::sleep(IDLE),
                }
            }
            Wanted::Draw(fd) => {
                let feed = match &mut feed {
                    Some(feed) => feed,
                    None => feed.insert(Feed::open(options.device)?),
                };
                let display = match &mut display {
                    Some(display) => display,
                    None => display.insert(Display::open(fd, options, &library)?),
                };
                if !holding {
                    display.output.acquire()?;
                    holding = true;
                }
                if display.frame(feed, desk)? {
                    desk.drawing();
                }
            }
        }
    }
}

/// 시작할 때 한 번 읽는 것.
struct Library {
    fonts: Fonts,
    assets: Assets,
    correction: Option<Correction>,
}

impl Library {
    fn open(options: &Options) -> Result<Self, Failure> {
        let folder = &options.assets;
        let font = std::fs::read(folder.join("fonts/PretendardVariable.ttf"));
        let font = font.map_err(|error| Failure::Assets.because(error))?;
        // 저장소에 이미 있는 글꼴이다. 한자처럼 첫 글꼴에 없는 글자가 나올 때만 읽는다.
        let shared = folder.join("../../../assets/fonts");
        let fallbacks = ["KaiGenGothicKR-Bold.ttf", "unifont.otf"].map(|name| shared.join(name));
        Ok(Self {
            fonts: Fonts::new(font, fallbacks.into())
                .map_err(|error| Failure::Assets.because(format_args!("{error:?}")))?,
            assets: Assets::load(&folder.join(Path::new("images")))
                .map_err(|error| Failure::Assets.because(error))?,
            // 명령을 불러 1초 가까이 걸릴 수 있다. 화면을 쥐기 전에 끝낸다.
            correction: color::correction(),
        })
    }
}

/// 화면과 GPU, 화면의 기억. 화면을 돌려준 뒤에도 들고 있어 다시 그릴 때 바로 시작한다.
struct Display<'a> {
    library: &'a Library,
    screen: Screen,
    scene: Scene,
    eyes: Option<Eyes>,
    output: Output,
    stats: Stats,
    last: Option<(Eye, u32)>,
}

impl<'a> Display<'a> {
    fn open(fd: RawFd, options: &Options, library: &'a Library) -> Result<Self, Failure> {
        Ok(Self {
            library,
            screen: Screen::new(options.device, &options.locale),
            scene: Scene::default(),
            eyes: None,
            output: Output::open(fd, options, &library.assets, library.correction)?,
            stats: Stats::default(),
            last: None,
        })
    }

    /// 화면을 돌려주고 카메라 연결도 놓는다.
    fn release(&mut self) -> Result<(), Failure> {
        self.screen.forget_touch();
        self.eyes = None;
        self.last = None;
        self.output.release()
    }

    /// 한 장을 그린다. 화면에 나갔으면 참이다.
    fn frame(&mut self, feed: &mut Feed, desk: &Desk) -> Result<bool, Failure> {
        feed.follow();
        let started = Instant::now();
        self.touch(feed, desk);
        let time = feed.time();
        let snapshot = feed.snapshot();
        let eyes = self.eyes.get_or_insert_with(Eyes::open);
        let (shown, frame) = eyes.look(snapshot, self.screen.device());
        self.screen.compose(
            Frame { snapshot, time, video: shown, layers: Layers::default() },
            &self.library.fonts,
            &mut self.scene,
        );
        let sky = frame.as_ref().filter(|frame| frame.frame_id % SKY_EVERY == 0).and_then(|frame| {
            // SAFETY: 방금 받은 장면이고 바로 읽는다. 겹쳐 쓰이더라도 밝기만 조금 틀린다.
            sky_brightness(unsafe { frame.pixels() }, frame.width, frame.height, frame.stride)
        });
        if let (Some(eye), Some(frame)) = (shown, &frame) {
            let before = self.last.replace((eye, frame.frame_id));
            if let Some((_, id)) = before.filter(|(last, _)| *last == eye) {
                self.stats.dropped += u64::from(frame.frame_id.saturating_sub(id.saturating_add(1)));
            }
        }
        self.output.paint(&self.scene, &self.library.fonts, Eyes::video(shown, frame))?;
        self.stats.add(started.elapsed());
        desk.keep_stats(self.stats);
        let visible = self.output.show()?;
        if let Some(sky) = sky {
            feed.set_sky(sky);
        }
        if let Some(feedback) = self.screen.presented(feed.time()).filter(|_| visible) {
            feed.reply(feedback);
        }
        Ok(visible)
    }

    fn touch(&mut self, feed: &mut Feed, desk: &Desk) {
        let screen = &mut self.screen;
        self.output.touches(|touch| {
            let press = match touch.phase {
                Phase::Down => Press::Down,
                Phase::Move => Press::Move,
                Phase::Up => Press::Up,
            };
            // 버튼은 첫 손가락만 본다. 충격 안내는 어느 손가락이든 취소한다.
            let first = touch.finger == 0;
            let snapshot = feed.snapshot();
            if !first && snapshot.shell.impact.is_none() {
                return;
            }
            let [x, y] = touch.at;
            match screen.touch(snapshot, press, Point::new(x, y)) {
                None => {}
                Some(Action::Settings { toggles }) => desk.send(Event::Settings { toggles }),
                Some(Action::CarrotWeb) => desk.send(Event::CarrotWeb),
                Some(Action::Experimental) => desk.send(Event::Experimental),
                Some(Action::Tapped) => desk.send(Event::Touched),
                Some(Action::Impact(feedback)) => feed.reply(feedback),
            }
        });
    }
}
