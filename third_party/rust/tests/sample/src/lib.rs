//! Proves that the bundled toolchain compiles, links and catches a panic at the
//! C boundary. Not used by openpilot.

#[unsafe(no_mangle)]
pub extern "C" fn sample_divide(a: i32, b: i32) -> i32 {
    std::panic::catch_unwind(|| a / b).unwrap_or(-1)
}
