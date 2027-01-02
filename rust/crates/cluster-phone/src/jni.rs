//! Exported JNI entry points of `io.zoompilot.jetlink.hud.ClusterNative`.
//! Argument handling lives in `native/jni.c`; these wrappers make the
//! symbols part of the cdylib's export list.
#![allow(non_snake_case)]
use std::ffi::c_void;

type Env = *mut c_void;
type Object = *mut c_void;

extern "C" {
    fn carrot_jni_nativeCreate(env: Env, cls: Object, root: Object, params: Object, w: i32, h: i32) -> i64;
    fn carrot_jni_nativeFeed(env: Env, cls: Object, handle: i64, data: Object, len: i32) -> u8;
    fn carrot_jni_nativeNavi(env: Env, cls: Object, handle: i64, data: Object, len: i32) -> i32;
    fn carrot_jni_nativeSetScreenMode(env: Env, cls: Object, handle: i64, mode: i32) -> u8;
    fn carrot_jni_nativeRender(env: Env, cls: Object, handle: i64, utc: i32, buffer: Object) -> u8;
    fn carrot_jni_nativeError(env: Env, cls: Object) -> Object;
    fn carrot_jni_nativeDestroy(env: Env, cls: Object, handle: i64);
}

/// # Safety
/// Called by the JVM with valid JNI arguments.
#[no_mangle]
pub unsafe extern "C" fn Java_io_zoompilot_jetlink_hud_ClusterNative_nativeCreate(
    env: Env,
    cls: Object,
    root: Object,
    params: Object,
    width: i32,
    height: i32,
) -> i64 {
    // SAFETY: JVM-provided arguments forwarded unchanged.
    unsafe { carrot_jni_nativeCreate(env, cls, root, params, width, height) }
}

/// # Safety
/// Called by the JVM with valid JNI arguments.
#[no_mangle]
pub unsafe extern "C" fn Java_io_zoompilot_jetlink_hud_ClusterNative_nativeFeed(
    env: Env,
    cls: Object,
    handle: i64,
    data: Object,
    len: i32,
) -> u8 {
    // SAFETY: JVM-provided arguments forwarded unchanged.
    unsafe { carrot_jni_nativeFeed(env, cls, handle, data, len) }
}

/// # Safety
/// Called by the JVM with valid JNI arguments.
#[no_mangle]
pub unsafe extern "C" fn Java_io_zoompilot_jetlink_hud_ClusterNative_nativeRender(
    env: Env,
    cls: Object,
    handle: i64,
    utc_offset_seconds: i32,
    buffer: Object,
) -> u8 {
    // SAFETY: JVM-provided arguments forwarded unchanged.
    unsafe { carrot_jni_nativeRender(env, cls, handle, utc_offset_seconds, buffer) }
}

/// # Safety
/// Called by the JVM with valid JNI arguments.
#[no_mangle]
pub unsafe extern "C" fn Java_io_zoompilot_jetlink_hud_ClusterNative_nativeError(
    env: Env,
    cls: Object,
) -> Object {
    // SAFETY: JVM-provided arguments forwarded unchanged.
    unsafe { carrot_jni_nativeError(env, cls) }
}

/// # Safety
/// Called by the JVM with valid JNI arguments.
#[no_mangle]
pub unsafe extern "C" fn Java_io_zoompilot_jetlink_hud_ClusterNative_nativeDestroy(
    env: Env,
    cls: Object,
    handle: i64,
) {
    // SAFETY: JVM-provided arguments forwarded unchanged.
    unsafe { carrot_jni_nativeDestroy(env, cls, handle) }
}

/// # Safety
/// Called by the JVM with valid JNI arguments.
#[no_mangle]
pub unsafe extern "C" fn Java_io_zoompilot_jetlink_hud_ClusterNative_nativeSetScreenMode(
    env: Env,
    cls: Object,
    handle: i64,
    mode: i32,
) -> u8 {
    // SAFETY: JVM-provided arguments forwarded unchanged.
    unsafe { carrot_jni_nativeSetScreenMode(env, cls, handle, mode) }
}

/// # Safety
/// Called by the JVM with valid JNI arguments.
#[no_mangle]
pub unsafe extern "C" fn Java_io_zoompilot_jetlink_hud_ClusterNative_nativeNavi(
    env: Env,
    cls: Object,
    handle: i64,
    data: Object,
    len: i32,
) -> i32 {
    // SAFETY: JVM-provided arguments forwarded unchanged.
    unsafe { carrot_jni_nativeNavi(env, cls, handle, data, len) }
}
