use std::{env, path::PathBuf};

fn main() {
    let here = PathBuf::from(env::var_os("CARGO_MANIFEST_DIR").unwrap());
    let root = here.ancestors().nth(6).expect("openpilot source tree");
    let cereal = root.join("openpilot/cereal");
    let car = root.join("opendbc_repo/opendbc/car");
    let mut generator = capnpc::CompilerCommand::new();
    generator
        .src_prefix(&cereal)
        .src_prefix(&car)
        .import_path(&car);
    for schema in [
        cereal.join("log.capnp"),
        cereal.join("custom.capnp"),
        cereal.join("deprecated.capnp"),
        car.join("car.capnp"),
    ] {
        println!("cargo:rerun-if-changed={}", schema.display());
        generator.file(schema);
    }
    println!(
        "cargo:rerun-if-changed={}",
        car.join("include/c++.capnp").display()
    );
    generator
        .run()
        .expect("compile openpilot schemas with capnp");

    #[cfg(feature = "native")]
    build_native(root, cereal);
}

#[cfg(feature = "native")]
fn build_native(root: &std::path::Path, cereal: PathBuf) {
    // Resolve headers and libraries from the same locked SCons environment.
    let python = std::process::Command::new("python3")
        .args([
            "-c",
            "import capnproto; print(capnproto.INCLUDE_DIR); print(capnproto.LIB_DIR)",
        ])
        .output()
        .expect("activate the openpilot build environment");
    assert!(
        python.status.success(),
        "missing build dependency capnproto"
    );
    let paths = String::from_utf8(python.stdout).unwrap();
    let mut paths = paths.lines();
    let includes = paths.next().unwrap();
    let libs = PathBuf::from(paths.next().unwrap());
    println!("cargo:rerun-if-env-changed=VIRTUAL_ENV");
    println!("cargo:rerun-if-changed=native");
    for path in [
        cereal.join("services.h"),
        cereal.join("gen/cpp"),
        root.join("msgq_repo/msgq/msgq.h"),
        root.join("openpilot/common/timing.h"),
    ] {
        println!("cargo:rerun-if-changed={}", path.display());
    }
    cc::Build::new()
        .cpp(true)
        .std("c++17")
        .include(root)
        .include(root.join("openpilot"))
        .include(cereal.join("gen/cpp"))
        .include(includes)
        .file("native/cw_shim.cpp")
        .compile("cw_shim");
    for (dir, name) in [
        (cereal.clone(), "socketmaster"),
        (root.join("msgq_repo"), "msgq"),
        (cereal, "cereal"),
        (libs.clone(), "capnp"),
        (libs, "kj"),
    ] {
        let lib = dir.join(format!("lib{name}.a"));
        assert!(lib.is_file(), "missing SCons dependency {}", lib.display());
        println!("cargo:rerun-if-changed={}", lib.display());
        println!("cargo:rustc-link-search=native={}", dir.display());
        println!("cargo:rustc-link-lib=static={name}");
    }
}
