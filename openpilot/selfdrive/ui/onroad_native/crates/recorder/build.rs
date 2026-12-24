//! 기기에서는 영상 압축 칩을 부르는 C++ 심을 함께 컴파일한다.

use std::path::PathBuf;

fn main() {
    println!("cargo:rustc-check-cfg=cfg(vidc)");
    println!("cargo:rerun-if-env-changed=CARROT_ONROAD_PC");
    println!("cargo:rerun-if-changed=native");
    if !on_device() {
        return;
    }
    let manifest = PathBuf::from(std::env::var_os("CARGO_MANIFEST_DIR").expect("cargo 가 넘겨준다"));
    let root = manifest.ancestors().nth(6).expect("openpilot 저장소 안의 crate");
    cc::Build::new()
        .cpp(true)
        .std("c++20")
        .include(root)
        .include(root.join("third_party/linux/include"))
        .flag("-fvisibility=hidden")
        .warnings(false)
        .file("native/encoder.cc")
        .compile("recorder_native");
    println!("cargo:rustc-cfg=vidc");
}

/// 압축 칩은 기기에만 있다. 기기가 아닌 aarch64 리눅스(CI)에서는 `CARROT_ONROAD_PC=1`로 뺀다. `ingest`와 같다.
fn on_device() -> bool {
    let is = |key: &str, value: &str| std::env::var(key).is_ok_and(|found| found == value);
    is("CARGO_CFG_TARGET_OS", "linux")
        && is("CARGO_CFG_TARGET_ARCH", "aarch64")
        && !is("CARROT_ONROAD_PC", "1")
}
