//! 메시지 스키마를 Rust 로 바꾸고, `native`이면 C++ 심을 함께 컴파일한다.

use std::path::{Path, PathBuf};

fn main() {
    let root = repo_root();
    generate_schema(&root);
    #[cfg(feature = "native")]
    compile_shim(&root);
}

fn repo_root() -> PathBuf {
    let manifest = PathBuf::from(std::env::var_os("CARGO_MANIFEST_DIR").expect("cargo 가 넘겨준다"));
    manifest.ancestors().nth(6).expect("openpilot 저장소 안의 crate").to_path_buf()
}

fn generate_schema(root: &Path) {
    let cereal = root.join("openpilot/cereal");
    let car = root.join("opendbc_repo/opendbc/car");
    let files = [
        cereal.join("log.capnp"),
        cereal.join("custom.capnp"),
        cereal.join("deprecated.capnp"),
        car.join("car.capnp"),
    ];
    let mut command = capnpc::CompilerCommand::new();
    command.src_prefix(&cereal).src_prefix(&car).import_path(&car);
    for file in &files {
        println!("cargo:rerun-if-changed={}", file.display());
        command.file(file);
    }
    println!("cargo:rerun-if-changed={}", car.join("include/c++.capnp").display());
    command.run().expect("capnp 스키마를 바꾸지 못했다");
}

/// SCons 가 만든 라이브러리에 기대지 않고 msgq 소스를 함께 컴파일한다.
#[cfg(feature = "native")]
fn compile_shim(root: &Path) {
    let msgq = root.join("msgq_repo");
    let ion = uses_ion();
    let buffers = if ion { "visionbuf_ion.cc" } else { "visionbuf.cc" };
    let mut build = cc::Build::new();
    build.cpp(true).std("c++20").include(&msgq).warnings(false);
    // 같은 이름의 msgq 가 Python 확장 모듈로 이미 올라와 있다. 서로 바뀌어 불리지 않게 감춘다.
    build.flag("-fvisibility=hidden").flag("-fvisibility-inlines-hidden");
    if ion {
        build.include(root.join("third_party/linux/include"));
    }
    for name in ["ipc.cc", "event.cc", "impl_msgq.cc", "impl_fake.cc", "msgq.cc"] {
        build.file(msgq.join("msgq").join(name));
    }
    for name in ["visionipc.cc", "visionipc_client.cc", "visionipc_server.cc", buffers] {
        build.file(msgq.join("msgq/visionipc").join(name));
    }
    for name in ["bus.cc", "camera.cc", "clock.cc", "signals.cc", "fake.cc"] {
        build.file(Path::new("native").join(name));
    }
    println!("cargo:rerun-if-changed=native");
    println!("cargo:rerun-if-changed={}", msgq.join("msgq").display());
    build.compile("ingest_native");
}

/// 기기의 카메라 버퍼는 ion 이라 PC 용 공유 메모리 코드로는 열지 못한다.
/// 기기가 아닌 aarch64 리눅스(CI)에서는 `CARROT_ONROAD_PC=1`로 PC 쪽을 고른다.
#[cfg(feature = "native")]
fn uses_ion() -> bool {
    println!("cargo:rerun-if-env-changed=CARROT_ONROAD_PC");
    let is = |key: &str, value: &str| std::env::var(key).is_ok_and(|found| found == value);
    is("CARGO_CFG_TARGET_OS", "linux")
        && is("CARGO_CFG_TARGET_ARCH", "aarch64")
        && !is("CARROT_ONROAD_PC", "1")
}
