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
    // Resolve headers and archives from the same environment as capnpc.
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
    println!("cargo:rerun-if-env-changed=CARROT_WEB_NATIVE_DIR");
    let candidate = env::var_os("CARROT_WEB_NATIVE_DIR").map(PathBuf::from);
    let mut build = cc::Build::new();
    build.cpp(true).std("c++17");
    let msgq = root.join("msgq_repo");
    let (headers, archives) = if let Some(dir) = candidate.as_ref() {
        assert!(dir.is_absolute(), "use an absolute candidate build path");
        assert_eq!(env::var("HOST").unwrap(), env::var("TARGET").unwrap());
        build.include(dir).cpp_link_stdlib(None::<&str>);
        (dir.join("cereal"), vec![(dir, "msgq"), (dir, "cereal")])
    } else {
        (
            cereal.clone(),
            vec![
                (&cereal, "socketmaster"),
                (&msgq, "msgq"),
                (&cereal, "cereal"),
            ],
        )
    };
    println!("cargo:rerun-if-changed=native");
    for path in [
        headers.join("services.h"),
        headers.join("gen/cpp"),
        msgq.join("msgq/msgq.h"),
        root.join("openpilot/common/timing.h"),
    ] {
        println!("cargo:rerun-if-changed={}", path.display());
    }
    build
        .include(&msgq)
        .include(root.join("openpilot"))
        .include(headers.join("gen/cpp"))
        .include(includes)
        .file("native/cw_shim.cpp")
        .compile("cw_shim");
    let mut archives = archives;
    archives.extend([(&libs, "capnp"), (&libs, "kj")]);
    let runtime;
    if candidate.is_some() {
        // Use the native compiler's runtime, never a hard-coded multiarch path.
        let output = build
            .get_compiler()
            .to_command()
            .arg("-print-file-name=libstdc++.a")
            .output()
            .expect("query the static C++ runtime");
        assert!(output.status.success());
        let file = PathBuf::from(String::from_utf8(output.stdout).unwrap().trim());
        assert!(file.is_absolute(), "missing static C++ runtime");
        runtime = file.parent().unwrap().to_path_buf();
        archives.push((&runtime, "stdc++"));
    }
    for (dir, name) in archives {
        let lib = dir.join(format!("lib{name}.a"));
        assert!(lib.is_file(), "missing native dependency {}", lib.display());
        println!("cargo:rerun-if-changed={}", lib.display());
        println!("cargo:rustc-link-search=native={}", dir.display());
        println!("cargo:rustc-link-lib=static={name}");
    }
}
