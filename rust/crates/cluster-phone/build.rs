fn main() {
    println!("cargo:rerun-if-changed=native/jni.c");
    // The JNI shim only exists in the Android library; host builds test the
    // C ABI directly.
    if std::env::var("CARGO_CFG_TARGET_OS").as_deref() == Ok("android") {
        cc::Build::new()
            .file("native/jni.c")
            .warnings(true)
            .compile("carrot_hud_jni");
    }
}
