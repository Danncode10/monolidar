//! Build script. On macOS the prebuilt ONNX Runtime calls `__isPlatformVersionAtLeast`,
//! which lives in clang's runtime library. rustc links with `-nodefaultlibs`, so we add it.

use std::process::Command;

fn main() {
    println!("cargo:rerun-if-changed=build.rs");
    if std::env::var("CARGO_CFG_TARGET_OS").as_deref() != Ok("macos") {
        return;
    }
    let Ok(out) = Command::new("xcrun")
        .args(["clang", "--print-resource-dir"])
        .output()
    else {
        println!("cargo:warning=xcrun not found; linking may fail");
        return;
    };
    let dir = String::from_utf8_lossy(&out.stdout).trim().to_string();
    let lib = std::path::Path::new(&dir).join("lib/darwin/libclang_rt.osx.a");
    if lib.is_file() {
        println!("cargo:rustc-link-arg={}", lib.display());
    } else {
        println!(
            "cargo:warning={} not found; linking may fail",
            lib.display()
        );
    }
}
