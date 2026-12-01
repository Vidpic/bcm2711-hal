//! Puts `link.x` where the linker finds it (the `rt` feature), like
//! `cortex-m-rt` does. Binaries link with `-C link-arg=-Tlink.x`.

use std::env;
use std::fs;
use std::path::PathBuf;

fn main() {
    println!("cargo:rerun-if-changed=link.x");
    if env::var_os("CARGO_FEATURE_RT").is_none() {
        return;
    }
    let out = PathBuf::from(env::var("OUT_DIR").unwrap());
    fs::copy("link.x", out.join("link.x")).unwrap();
    println!("cargo:rustc-link-search={}", out.display());

    // This crate's examples enable `defmt` only to build it; they have no
    // defmt logger, so they cannot link defmt.x. Its metadata sections then
    // need a rule (not loaded, as in defmt.x), or the linker may put them
    // at 0x80000 in front of `_start`. Applies to the examples only.
    if env::var_os("CARGO_FEATURE_DEFMT").is_some() {
        fs::write(
            out.join("examples-defmt.x"),
            "SECTIONS { .defmt 1 (INFO) : { KEEP(*(.defmt.end .defmt.end.*)) *(.defmt.*) } }\n",
        )
        .unwrap();
        println!("cargo:rustc-link-arg-examples=-Texamples-defmt.x");
    }
}
