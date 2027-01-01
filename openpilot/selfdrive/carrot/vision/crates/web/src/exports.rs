//! 자바스크립트가 부르는 함수. 실패하면 0 을 주고 까닭은 [`abi`]에 적는다.

use std::cell::RefCell;

use components::{Eye, Framing};
use raster::glow;

use crate::easel::Easel;

thread_local! {
    static EASEL: RefCell<Option<Easel>> = const { RefCell::new(None) };
}

fn told(done: Result<u32, String>) -> u32 {
    done.unwrap_or_else(|reason| {
        abi::complain(reason);
        0
    })
}

fn with(work: impl FnOnce(&mut Easel) -> Result<u32, String>) -> u32 {
    told(EASEL.with_borrow_mut(|easel| work(easel.as_mut().ok_or("화면을 열지 않았습니다")?)))
}

/// 받은 바이트가 글꼴이다. 한국어가 아니면 영어로 적는다. 이 글꼴에는 한자가 없다.
#[unsafe(no_mangle)]
pub extern "C" fn screen_open(korean: u32) -> u32 {
    let language = if korean != 0 { "ko" } else { "en" };
    told(Easel::new(abi::take(), language).map(|easel| {
        EASEL.set(Some(easel));
        1
    }))
}

/// 보이는 크기(CSS px)와 캔버스의 폭(px), 영상의 크기. 캔버스의 높이를 준다.
/// `camera`는 영상 전체가 보이는 크기의 몇 배인지이고, 0 이면 기기와 같고 음수면 꽉 채운다.
#[unsafe(no_mangle)]
pub extern "C" fn screen_resize(width: f32, height: f32, pixels: u32, camera: f32) -> u32 {
    let framing = match camera {
        0.0 => Framing::Device,
        share if share > 0.0 => Framing::Whole(share),
        _ => Framing::Fill,
    };
    with(|easel| easel.resize(width.max(1.0), height.max(1.0), pixels.max(1), framing))
}

#[unsafe(no_mangle)]
pub extern "C" fn screen_reset() {
    with(|easel| {
        easel.reset();
        Ok(1)
    });
}

/// 받은 바이트가 값이다. 읽을 수 없는 값이면 0 이고 화면은 그대로다.
#[unsafe(no_mangle)]
pub extern "C" fn screen_step(seconds: f64, video: u32, wide: u32) -> u32 {
    let Ok((_, snapshot)) = abi::read(wire::decode) else { return 0 };
    let eye = if wide != 0 { Eye::Wide } else { Eye::Road };
    with(|easel| {
        easel.step(snapshot, seconds, (video != 0).then_some(eye));
        Ok(1)
    })
}

/// `texture`는 `webgl`이 준 번호이고 0 이면 영상이 없다.
#[unsafe(no_mangle)]
pub extern "C" fn screen_draw(texture: u32) -> u32 {
    with(|easel| easel.draw(glow::Texture::from_id(texture)).map(|()| 1))
}

/// 내비 앱이 목적지로 안내하는 중이면 1.
#[unsafe(no_mangle)]
pub extern "C" fn screen_guided() -> u32 {
    with(|easel| Ok(easel.is_guided().into()))
}
