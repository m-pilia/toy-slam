//! vins_sys copies libvins_core.so next to the binaries; find it there.

fn main() {
    println!("cargo:rustc-link-arg-bins=-Wl,-rpath,$ORIGIN");
}
