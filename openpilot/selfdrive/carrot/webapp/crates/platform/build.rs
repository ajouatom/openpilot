use std::{env, path::PathBuf};

fn main() {
    if env::var_os("CARGO_CFG_UNIX").is_none() {
        return;
    }

    // CarParamsPersistent is a standalone CarParams message. No cereal/IPC build needed.
    let here = PathBuf::from(env::var_os("CARGO_MANIFEST_DIR").unwrap());
    let root = here.ancestors().nth(6).expect("openpilot source tree");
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
