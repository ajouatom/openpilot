//! WASM 모듈과 자바스크립트가 바이트와 오류를 주고받는 자리.
//!
//! 자바스크립트는 [`abi_input`]으로 자리를 받아 바이트를 쓰고 길이와 함께 다른 함수를 부른다.
//! 함수가 멈추면(trap) 그 모듈은 버리고, 까닭은 [`abi_trouble`]에서 읽는다.

use std::cell::{Cell, RefCell};

thread_local! {
    static INPUT: RefCell<Vec<u8>> = const { RefCell::new(Vec::new()) };
    static TROUBLE: RefCell<String> = const { RefCell::new(String::new()) };
    static LISTENING: Cell<bool> = const { Cell::new(false) };
}

/// `len` 바이트를 쓸 자리. 다음에 부를 때까지 그대로 있다.
#[unsafe(no_mangle)]
pub extern "C" fn abi_input(len: usize) -> *mut u8 {
    listen();
    INPUT.with_borrow_mut(|bytes| {
        bytes.resize(len, 0);
        bytes.as_mut_ptr()
    })
}

/// 받은 바이트를 본다.
pub fn read<T>(see: impl FnOnce(&[u8]) -> T) -> T {
    INPUT.with_borrow(|bytes| see(bytes))
}

/// 받은 바이트를 가져간다. 큰 것을 두 벌 두지 않는다.
pub fn take() -> Vec<u8> {
    INPUT.take()
}

/// 마지막 오류의 글. 길이는 [`abi_trouble_len`]이다.
#[unsafe(no_mangle)]
pub extern "C" fn abi_trouble() -> *const u8 {
    TROUBLE.with_borrow(|text| text.as_ptr())
}

#[unsafe(no_mangle)]
pub extern "C" fn abi_trouble_len() -> usize {
    TROUBLE.with_borrow(String::len)
}

/// 오류를 적어 둔다.
pub fn complain(text: impl std::fmt::Display) {
    TROUBLE.set(text.to_string());
}

/// 패닉의 글을 적어 둔다. WASM 에서는 그 뒤 바로 멈춘다.
fn listen() {
    if !LISTENING.replace(true) {
        std::panic::set_hook(Box::new(|info| complain(info)));
    }
}
