fn main() {
    println!("cargo:rerun-if-changed=native/jni.c");
    println!("cargo:rerun-if-changed=native/h264.c");
    // The JNI shim only exists in the Android library; host builds test the
    // C ABI directly.
    if std::env::var("CARGO_CFG_TARGET_OS").as_deref() == Ok("android") {
        cc::Build::new()
            .file("native/jni.c")
            .file("native/h264.c")
            .warnings(true)
            .compile("carrot_hud_jni");
        // __android_log_write: the renderer's stderr goes to logcat.
        println!("cargo:rustc-link-lib=log");
        // MediaCodec and AImageReader: the navigation map video.
        println!("cargo:rustc-link-lib=mediandk");
    }
}
