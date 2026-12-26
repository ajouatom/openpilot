//! 주행 기록을 온로드 화면의 값으로 바꾸는 WASM. 웹의 기록 작업자(Web Worker)가 쓴다.
//!
//! 자바스크립트는 압축을 푼 기록을 [`abi::abi_input`]에 조각조각 쓰고 [`replay_feed`]를 부른다. [`replay_finish`] 뒤에
//! 값이 이어 붙은 [`replay_values`]와, 값마다의 끝([`replay_ends`]) · 기록 시각([`replay_times`]) · 장면 번호([`replay_frames`])를 가져간다.

mod clock;
mod film;
mod split;

use std::cell::RefCell;

use film::Film;
use split::Split;

#[derive(Default)]
struct Reel {
    split: Split,
    film: Film,
}

thread_local! {
    static REEL: RefCell<Reel> = RefCell::default();
}

/// 보는 사람의 시각이 UTC 보다 앞선 분. 기록에는 시간대가 없다.
#[unsafe(no_mangle)]
pub extern "C" fn replay_open(zone_minutes: i32) {
    REEL.set(Reel { split: Split::default(), film: Film::new(zone_minutes) });
}

/// 받은 조각을 읽는다. 기록이 깨져 더 읽을 수 없으면 0 이다.
#[unsafe(no_mangle)]
pub extern "C" fn replay_feed() -> u32 {
    REEL.with_borrow_mut(|Reel { split, film }| {
        let read = abi::read(|bytes| split.push(bytes, |event| film.take(event)));
        u32::from(read.is_ok())
    })
}

/// 남은 것까지 읽고 값의 개수를 준다.
#[unsafe(no_mangle)]
pub extern "C" fn replay_finish() -> usize {
    REEL.with_borrow_mut(|reel| {
        reel.film.finish();
        reel.film.times.len()
    })
}

#[unsafe(no_mangle)]
pub extern "C" fn replay_values() -> *const u8 {
    REEL.with_borrow(|reel| reel.film.values.as_ptr())
}

#[unsafe(no_mangle)]
pub extern "C" fn replay_ends() -> *const u32 {
    REEL.with_borrow(|reel| reel.film.ends.as_ptr())
}

/// 기록 시각(ns). `u64`이다.
#[unsafe(no_mangle)]
pub extern "C" fn replay_times() -> *const u64 {
    REEL.with_borrow(|reel| reel.film.times.as_ptr())
}

/// 모델이 본 도로 카메라의 장면 번호. 모델 없이 시각으로만 정한 값이면 `u32::MAX`이다.
#[unsafe(no_mangle)]
pub extern "C" fn replay_frames() -> *const u32 {
    REEL.with_borrow(|reel| reel.film.frames.as_ptr())
}
