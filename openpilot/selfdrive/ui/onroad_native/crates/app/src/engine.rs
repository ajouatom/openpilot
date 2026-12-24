//! 그리는 스레드의 한 바퀴: 카메라 장면을 기다리고, 값을 정하고, 화면을 만들어 내보낸다.

use std::os::fd::RawFd;
use std::path::Path;
use std::time::{Duration, Instant};

use components::{Action, Eye, Frame, Layers, Press, Screen};
use model::UiSnapshot;
use platform::clock;
use platform::color::{self, Correction};
use platform::touch::Phase;
use raster::Assets;
use scene::{Fonts, Point, Scene};

use crate::Failure;
use crate::app::{Follow, Options};
use crate::feed::{self, Eyes, Feed, sky_brightness};
use crate::output::Output;
use crate::session::{Desk, Event, Wanted};
use crate::stats::Stats;

/// 하늘 밝기는 천천히 바뀐다. 카메라 장면 이만큼마다 한 번 잰다.
const SKY_EVERY: u32 = 10;

/// 쉬는 동안 메시지를 받는 간격. 그릴 때와 같이 20 Hz 다.
const REST_TICK: Duration = Duration::from_millis(50);

/// 이만큼 쉬었으면 그사이 새로 온 카메라 장면이 있다. 그보다 짧으면 다음 장면을 기다린다.
const LONG_REST: Duration = Duration::from_millis(100);

pub fn run(desk: &Desk, options: &Options) -> Result<(), Failure> {
    let library = Library::open(options)?;
    // 막은 신호는 자식에게도 이어진다. 화면 보정 값을 묻는 명령이 끝난 뒤, 다른 스레드를 만들기 전이어야 한다.
    ingest::block_stop_signals();
    let mut feed: Option<Feed> = None;
    let mut display: Option<Display<'_>> = None;
    let mut holding = false;
    let mut released = Instant::now();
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
                    released = Instant::now();
                }
                desk.resting();
                let Some(feed) = &mut feed else {
                    // 처음 화면을 쥐기 전에는 메시지도 열지 않는다.
                    desk.wait_for_call(Duration::MAX);
                    continue;
                };
                // 장면이 아니라 부르기를 기다린다. 화면을 다시 쥘 때 바로 깨어난다.
                desk.wait_for_call(REST_TICK);
                // 그리지 않아도 값은 이어서 셈한다. 멈추면 그사이 끝난 주행의 값이 다음 주행의 것으로 보인다.
                feed.gather();
                let snapshot = feed.snapshot();
                if let Some(display) = &mut display {
                    display.rest(snapshot)?;
                }
            }
            Wanted::Draw(fd) => {
                // 쉬는 동안에도 이어서 받았으면 가진 값으로 첫 장을 바로 그린다.
                let at_once = !holding && feed.is_some() && released.elapsed() >= LONG_REST;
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
                if display.frame(feed, desk, at_once)? {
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
        // 저장소에 이미 있는 글꼴이다. 한자처럼 첫 글꼴에 없는 글자가 나올 때 쓴다.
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
    follow: Follow,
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
            follow: options.follow,
            screen: Screen::new(options.device, &options.locale),
            scene: Scene::default(),
            eyes: None,
            output: Output::open(fd, options, &library.assets, library.correction)?,
            stats: Stats::default(),
            last: None,
        })
    }

    /// 화면을 돌려준다. 카메라 연결은 [`rest`](Self::rest)가 주행이 끝난 것을 보고 놓는다.
    fn release(&mut self) -> Result<(), Failure> {
        self.screen.forget_touch();
        if let Some(eyes) = &mut self.eyes {
            eyes.close();
        }
        self.last = None;
        self.output.release()
    }

    /// 쉬는 동안의 한 바퀴.
    fn rest(&mut self, now: &UiSnapshot) -> Result<(), Failure> {
        self.screen.rest(now);
        // 연결할 때마다 msgq 의 구독 자리를 하나씩 쓰므로 주행 중에는 두고 다시 쓴다.
        if !now.drive.started && self.eyes.take().is_some() {
            self.output.forget_camera()?;
        }
        Ok(())
    }

    /// 다음 장면을 기다려 한 장을 그린다. `at_once`면 기다리지 않고 가진 것으로 그린다. 화면에 걸었으면 참이다.
    fn frame(&mut self, feed: &mut Feed, desk: &Desk, at_once: bool) -> Result<bool, Failure> {
        self.output.settle()?;
        let by_camera = self.follow == Follow::Camera;
        let eyes = self.eyes.get_or_insert_with(Eyes::open);
        let wait = if at_once {
            Duration::ZERO
        } else if by_camera && eyes.linked() {
            feed::TIMEOUT
        } else {
            // 카메라가 없어도 모델을 따라 계속 그려 경고가 멈추지 않게 한다.
            feed.follow();
            Duration::ZERO
        };
        let (shown, frame) = eyes.look(feed.last(), self.screen.device(), wait);
        // 기다리는 사이 화면을 달라고 했으면 한 장 더 그리지 않고 돌려준다.
        if !matches!(desk.wanted(), Wanted::Draw(_)) {
            return Ok(false);
        }
        // 기다린 시간은 그린 시간에 넣지 않는다.
        let started = Instant::now();
        feed.gather();
        match (shown, &frame) {
            (Some(_), Some(frame)) if by_camera => feed.set_shown(Some(frame.end_ns)),
            // 지난 장면을 다시 깐다.
            (Some(_), _) => {}
            (None, _) => feed.set_shown(None),
        }
        touch(&mut self.screen, &mut self.output, feed, desk);
        let time = feed.time();
        let snapshot = feed.snapshot();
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
        let taken_ns = frame.as_ref().map(|frame| frame.start_ns);
        self.output.paint(&self.scene, &self.library.fonts, Eyes::video(shown, frame))?;
        self.stats.add(started.elapsed());
        desk.keep_stats(self.stats);
        let visible = self.output.show()?;
        self.stats.uneven = self.output.uneven();
        if let Some(taken_ns) = taken_ns.filter(|_| visible) {
            self.stats.shown(Duration::from_nanos(clock::monotonic_ns().saturating_sub(taken_ns)));
        }
        if let Some(sky) = sky {
            feed.set_sky(sky);
        }
        if let Some(feedback) = self.screen.presented(feed.time()).filter(|_| visible) {
            feed.reply(feedback);
        }
        Ok(visible)
    }
}

fn touch(screen: &mut Screen, output: &mut Output, feed: &mut Feed, desk: &Desk) {
    output.touches(|touch| {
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
