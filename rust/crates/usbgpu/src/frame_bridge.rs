//! Per-frame CPU work for the pinned tinygrad worker. Built as a standalone cdylib.
//! Never invoke the GPU, change a tensor, or hold a Python pointer across calls.

/// # Safety
/// The caller keeps an aligned, contiguous native-endian NumPy float16/32 array
/// of exactly `count` elements alive and immutable for the call.
#[no_mangle]
pub unsafe extern "C" fn egpu_finite_v1(data: *const u8, count: usize, width: usize) -> bool {
    if data.is_null() || !(1..=1_000_000).contains(&count) {
        return false;
    }
    // A reduction lets LLVM vectorize the common case without allocating a mask.
    match width {
        4 if data.cast::<u32>().is_aligned() => {
            // SAFETY: the caller checks dtype, size, alignment and contiguity.
            let values = unsafe { std::slice::from_raw_parts(data.cast::<u32>(), count) };
            values
                .iter()
                .fold(true, |ok, x| ok & (x & 0x7f80_0000 != 0x7f80_0000))
        }
        2 if data.cast::<u16>().is_aligned() => {
            // SAFETY: binary16 bits fit an aligned u16. All exponent bits set means Inf or NaN.
            let bits = unsafe { std::slice::from_raw_parts(data.cast::<u16>(), count) };
            bits.iter().fold(true, |ok, x| ok & (x & 0x7c00 != 0x7c00))
        }
        _ => false,
    }
}

/// # Safety
/// values and the exclusive, non-overlapping triples are live double arrays
/// of count and 3 * count elements respectively, owned by the worker thread.
#[no_mangle]
pub unsafe extern "C" fn egpu_metrics_v1(
    triples: *mut f64,
    values: *const f64,
    count: usize,
) -> bool {
    if count > 64
        || triples.is_null()
        || values.is_null()
        || !triples.is_aligned()
        || !values.is_aligned()
    {
        return false;
    }
    // SAFETY: the Python adapter supplies two independent arrays with the above lengths.
    let samples = unsafe { std::slice::from_raw_parts_mut(triples, 3 * count) };
    let values = unsafe { std::slice::from_raw_parts(values, count) };
    for (sample, &value) in samples.chunks_exact_mut(3).zip(values) {
        if value.is_finite() {
            sample[0] += value;
            if sample[2] == 0. || value > sample[1] {
                sample[1] = value;
            }
            sample[2] += 1.;
        }
    }
    true
}
