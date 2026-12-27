//! 브라우저에서 온로드 화면을 그린다. 자바스크립트가 부르는 함수는 [`exports`]에 있다.
//!
//! 모듈 하나가 화면 하나다. 자바스크립트는 화면마다 모듈을 새로 띄우고, 그래픽을 잃거나 모듈이 멈추면
//! 통째로 버린다. 그래서 되살리는 코드가 없다.

#[cfg(target_arch = "wasm32")]
mod easel;
#[cfg(target_arch = "wasm32")]
mod exports;
#[cfg(any(target_arch = "wasm32", test))]
mod room;
#[cfg(any(target_arch = "wasm32", test))]
mod tidy;
