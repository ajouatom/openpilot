use std::{
    env,
    path::{Path, PathBuf},
    process::Command,
};

fn extract(script: &Path, inputs: &[PathBuf]) {
    println!("cargo:rerun-if-changed={}", script.display());
    for path in inputs {
        println!("cargo:rerun-if-changed={}", path.display());
    }
    let status = Command::new("python3")
        .args(["-I", "-B"])
        .arg(script)
        .args(inputs)
        .status()
        .expect("run prebuild extraction");
    assert!(status.success(), "extraction failed: {}", script.display());
}

fn main() {
    if env::var_os("CARGO_CFG_UNIX").is_none() {
        return;
    }

    // CarParamsPersistent is a standalone CarParams message. No cereal/IPC build needed.
    let here = PathBuf::from(env::var_os("CARGO_MANIFEST_DIR").unwrap());
    let root = here.ancestors().nth(6).expect("openpilot source tree");
    // Extract branch metadata without importing device modules.
    extract(
        &here.join("model_choices.py"),
        &[
            root.join("rust/crates/carrot-server/src/egpu_library.rs"),
            root.join("rust/crates/jetlink/src/jetson_pick.rs"),
            root.join("rust/crates/usbgpu/src/library.rs"),
        ],
    );
    extract(
        &here.join("backup_keys.py"),
        &[
            root.join("openpilot/common/params_keys.h"),
            root.join("openpilot/cereal/log.capnp"),
        ],
    );

    let car = root.join("opendbc_repo/opendbc/car");
    let schema = car.join("car.capnp");
    println!("cargo:rerun-if-changed={}", schema.display());
    println!(
        "cargo:rerun-if-changed={}",
        car.join("include/c++.capnp").display()
    );
    capnpc::CompilerCommand::new()
        .src_prefix(&car)
        .import_path(&car)
        .file(schema)
        .run()
        .expect("compile opendbc car.capnp with capnp");
}
