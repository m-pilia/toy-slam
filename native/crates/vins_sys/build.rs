//! Builds native/vins with CMake (always Release: VINS is unusable unoptimized)
//! and copies libvins_core.so next to the Rust outputs of this profile.

use std::env;
use std::path::PathBuf;
use std::process::Command;

// Must match minSdk in app/build.gradle.kts.
const ANDROID_API_LEVEL: u32 = 31;

fn main() {
    let manifest_dir = PathBuf::from(env::var("CARGO_MANIFEST_DIR").unwrap());
    let source_dir = manifest_dir.join("../../vins").canonicalize().unwrap();
    let out_dir = PathBuf::from(env::var("OUT_DIR").unwrap());
    let build_dir = out_dir.join("cmake");
    let is_android = env::var("CARGO_CFG_TARGET_OS").unwrap() == "android";

    println!("cargo:rerun-if-changed={}", source_dir.display());
    for variable in ["DEPS_HOST", "DEPS_ANDROID", "ANDROID_NDK_HOME"] {
        println!("cargo:rerun-if-env-changed={variable}");
    }

    let mut configure = Command::new("cmake");
    configure
        .arg("-S")
        .arg(&source_dir)
        .arg("-B")
        .arg(&build_dir)
        .args(["-G", "Ninja", "-DCMAKE_BUILD_TYPE=Release"]);
    if is_android {
        let ndk = env::var("ANDROID_NDK_HOME").expect("ANDROID_NDK_HOME must point at the NDK");
        let deps = env::var("DEPS_ANDROID").expect("DEPS_ANDROID must be set (build container)");
        configure
            .arg(format!(
                "-DCMAKE_TOOLCHAIN_FILE={ndk}/build/cmake/android.toolchain.cmake"
            ))
            .arg("-DANDROID_ABI=arm64-v8a")
            .arg(format!("-DANDROID_PLATFORM=android-{ANDROID_API_LEVEL}"))
            .arg("-DANDROID_STL=c++_shared")
            .arg(format!("-DCMAKE_FIND_ROOT_PATH=/opt/deps/eigen;{deps}"))
            .arg(format!("-DDEPS_DIR={deps}"));
    } else {
        let deps = env::var("DEPS_HOST").expect("DEPS_HOST must be set (build container)");
        configure.arg(format!("-DDEPS_DIR={deps}"));
    }
    run(&mut configure);
    run(Command::new("cmake").arg("--build").arg(&build_dir));

    let library = build_dir.join("libvins_core.so");
    // OUT_DIR is below <profile dir>/build/, at a depth that varies between
    // Cargo versions.
    let profile_dir = out_dir
        .ancestors()
        .find(|dir| dir.file_name().is_some_and(|name| name == "build"))
        .and_then(|build| build.parent())
        .expect("OUT_DIR is inside a build/ directory");
    std::fs::copy(&library, profile_dir.join("libvins_core.so")).unwrap();

    println!("cargo:rustc-link-search=native={}", build_dir.display());
    println!("cargo:rustc-link-lib=dylib=vins_core");
    // For build scripts of dependents (DEP_VINS_CORE_LIB_DIR).
    println!("cargo:lib_dir={}", profile_dir.display());
}

fn run(command: &mut Command) {
    let status = command
        .status()
        .unwrap_or_else(|error| panic!("cannot run {command:?}: {error}"));
    assert!(status.success(), "{command:?} failed with {status}");
}
