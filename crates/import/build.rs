use std::{
    env, fs,
    path::{Path, PathBuf},
};

const COMMON_LIBS: &[&str] = &[
    "TKernel",
    "TKMath",
    "TKG2d",
    "TKG3d",
    "TKGeomBase",
    "TKGeomAlgo",
    "TKPrim",
    "TKBO",
    "TKBRep",
    "TKTopAlgo",
    "TKShHealing",
    "TKMesh",
    "TKXSBase",
    "TKLCAF",
    "TKCAF",
    "TKCDF",
    "TKXCAF",
];

const STEP_LIBS_NEW: &[&str] = &["TKDESTEP", "TKDE"];
const STEP_LIBS_OLD: &[&str] = &[
    "TKSTEP",
    "TKSTEPBase",
    "TKSTEPAttr",
    "TKSTEP209",
    "TKXDESTEP",
];
const IGES_LIBS_NEW: &[&str] = &["TKDEIGES"];
// OCCT 7.6 ships the legacy IGES translator and its XCAF adapter as two toolkits.
const IGES_LIBS_OLD: &[&str] = &["TKIGES", "TKXDEIGES"];

fn main() {
    println!("cargo:rerun-if-changed=helper/step_xcaf_helper.cpp");
    println!("cargo:rerun-if-env-changed=OCCT_INCLUDE_DIR");
    println!("cargo:rerun-if-env-changed=OCCT_LIB_DIR");

    if env::var_os("CARGO_FEATURE_STEP_XCAF_NATIVE_HELPER").is_none() {
        return;
    }

    if env::var("CARGO_CFG_TARGET_OS").ok().as_deref() != Some("linux") {
        panic!("the bundled STEP/XCAF helper is currently supported on Linux only");
    }

    let manifest_dir =
        PathBuf::from(env::var_os("CARGO_MANIFEST_DIR").expect("Cargo sets CARGO_MANIFEST_DIR"));
    let out_dir = PathBuf::from(env::var_os("OUT_DIR").expect("Cargo sets OUT_DIR"));
    let executable = out_dir.join("mecha-step-xcaf-helper");

    if env::var_os("DOCS_RS").is_some() {
        fs::write(&executable, []).expect("OUT_DIR is writable");
        println!(
            "cargo:rustc-env=MECHALAB_STEP_XCAF_HELPER={}",
            executable.display()
        );
        return;
    }

    let include_dir = env::var_os("OCCT_INCLUDE_DIR")
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from("/usr/include/opencascade"));
    if !include_dir.join("Standard_Version.hxx").is_file() {
        panic!(
            "Open CASCADE headers were not found at {}. Install the OCCT development packages or set OCCT_INCLUDE_DIR.",
            include_dir.display()
        );
    }

    let library_dir = find_library_dir();
    let uses_new_step_libraries = library_dir
        .as_ref()
        .is_some_and(|directory| has_library(directory, "TKDESTEP"));
    let step_libraries = if uses_new_step_libraries {
        STEP_LIBS_NEW
    } else {
        STEP_LIBS_OLD
    };
    let iges_libraries = if library_dir
        .as_ref()
        .is_some_and(|directory| has_library(directory, "TKDEIGES"))
    {
        IGES_LIBS_NEW
    } else {
        IGES_LIBS_OLD
    };

    let source = manifest_dir.join("helper/step_xcaf_helper.cpp");
    let compiler = cc::Build::new()
        .cpp(true)
        .std("c++17")
        .opt_level(2)
        .get_compiler();
    let mut command = compiler.to_command();
    command
        .arg("-I")
        .arg(&include_dir)
        .arg(&source)
        .args(["-pthread", "-o"])
        .arg(&executable);

    if let Some(directory) = &library_dir {
        command
            .arg(format!("-L{}", directory.display()))
            .arg(format!("-Wl,-rpath,{}", directory.display()));
    }

    for library in COMMON_LIBS
        .iter()
        .chain(step_libraries.iter())
        .chain(iges_libraries.iter())
    {
        command.arg(format!("-l{library}"));
    }
    command.arg("-lcrypto").arg("-ldl");

    let status = command
        .status()
        .unwrap_or_else(|error| panic!("cannot execute the C++ compiler: {error}"));
    assert!(
        status.success(),
        "building the Open CASCADE STEP/XCAF helper failed: {status}"
    );

    println!(
        "cargo:rustc-env=MECHALAB_STEP_XCAF_HELPER={}",
        executable.display()
    );
}

fn has_library(directory: &Path, name: &str) -> bool {
    [
        directory.join(format!("lib{name}.so")),
        directory.join(format!("lib{name}.a")),
        directory.join(format!("lib{name}.dylib")),
    ]
    .iter()
    .any(|path| path.is_file())
}

fn find_library_dir() -> Option<PathBuf> {
    if let Some(directory) = env::var_os("OCCT_LIB_DIR") {
        return Some(PathBuf::from(directory));
    }

    [
        "/usr/lib",
        "/usr/lib64",
        "/usr/lib/x86_64-linux-gnu",
        "/usr/lib/aarch64-linux-gnu",
    ]
    .into_iter()
    .map(PathBuf::from)
    .find(|directory| has_library(directory, "TKernel"))
}
