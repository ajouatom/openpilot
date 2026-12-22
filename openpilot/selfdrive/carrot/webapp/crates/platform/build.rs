use std::{env, path::PathBuf, process::Command};

fn main() {
    if env::var_os("CARGO_CFG_UNIX").is_none() {
        return;
    }

    // CarParamsPersistent is a standalone CarParams message. No cereal/IPC build needed.
    let here = PathBuf::from(env::var_os("CARGO_MANIFEST_DIR").unwrap());
    let root = here.ancestors().nth(6).expect("openpilot source tree");
    // Extract the branch's own choices at build time without importing modeld.
    let catalog = root.join("openpilot/common/big_model_catalog.py");
    let library = root.join("openpilot/selfdrive/modeld/model_library.py");
    let generator = here.join("model_choices.py");
    for path in [&catalog, &library, &generator] {
        println!("cargo:rerun-if-changed={}", path.display());
    }
    let choices = Command::new("python3")
        .args(["-I", "-B"])
        .arg(generator)
        .arg(catalog)
        .arg(library)
        .status()
        .expect("run prebuild model catalog extraction");
    assert!(choices.success(), "incompatible model catalog");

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
