//! `std::stof` semantics (formerly the C++ shim `native/params_numeric.cc`):
//! leading whitespace, a numeric prefix, hex/inf/nan; no conversion or a
//! range error is invalid.
pub(super) mod ffi {
    pub struct FloatResult {
        pub value: f32,
        pub valid: bool,
    }

    /// This thread's errno (bionic names the accessor `__errno`).
    unsafe fn errno() -> *mut libc::c_int {
        #[cfg(target_os = "android")]
        // SAFETY: bionic's per-thread errno location.
        let location = unsafe { libc::__errno() };
        #[cfg(not(target_os = "android"))]
        // SAFETY: glibc/musl per-thread errno location.
        let location = unsafe { libc::__errno_location() };
        location
    }

    pub fn params_float(bytes: &[u8]) -> FloatResult {
        if bytes.is_empty() {
            return FloatResult {
                value: 0.0,
                valid: true,
            };
        }
        // std::string keeps embedded NULs, but strtof stops at the first.
        let mut short = [0; 65];
        let mut large;
        let text: &[u8] = if bytes.len() < short.len() {
            short[..bytes.len()].copy_from_slice(bytes);
            &short
        } else if bytes.contains(&0) {
            bytes
        } else {
            large = Vec::with_capacity(bytes.len() + 1);
            large.extend_from_slice(bytes);
            large.push(0);
            &large
        };
        let mut rest: *mut libc::c_char = std::ptr::null_mut();
        // SAFETY: `text` is NUL-terminated and outlives the call; errno is
        // this thread's.
        let value = unsafe {
            *errno() = 0;
            libc::strtof(text.as_ptr().cast(), &mut rest)
        };
        // SAFETY: as above.
        let range = unsafe { *errno() } == libc::ERANGE;
        if rest.cast_const() == text.as_ptr().cast() || range {
            return FloatResult {
                value: 0.0,
                valid: false,
            };
        }
        FloatResult { value, valid: true }
    }

    #[cfg(test)]
    mod tests {
        use super::params_float;

        #[test]
        fn handles_the_inline_boundary_and_embedded_nul() {
            for len in [64, 65, 128] {
                let mut bytes = vec![b' '; len - 1];
                bytes.push(b'7');
                let result = params_float(&bytes);
                assert!(result.valid);
                assert_eq!(result.value, 7.0);
                bytes.extend_from_slice(b"\0.5");
                assert_eq!(params_float(&bytes).value, 7.0);
                bytes[0] = 0;
                assert!(!params_float(&bytes).valid);
            }
        }

        #[test]
        fn matches_stof() {
            for (text, value, valid) in [
                ("", 0.0, true),
                ("1.5", 1.5, true),
                ("  2.25abc", 2.25, true),
                ("-3", -3.0, true),
                ("0x10", 16.0, true),
                ("abc", 0.0, false),
                ("1e50", 0.0, false),
                ("1\05", 1.0, true),
            ] {
                let result = params_float(text.as_bytes());
                assert_eq!((result.value, result.valid), (value, valid), "{text:?}");
            }
            assert!(params_float(b"inf").value.is_infinite());
        }
    }
}
