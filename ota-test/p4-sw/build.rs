//! Linker scripts for the ESP32-P4 rev < v3 memory map (see ld/memory_p4v1.x).
fn main() {
    let manifest = std::path::PathBuf::from(std::env::var("CARGO_MANIFEST_DIR").unwrap());
    println!("cargo:rustc-link-search={}", manifest.join("ld").display());
    println!("cargo:rerun-if-changed=ld");
}
