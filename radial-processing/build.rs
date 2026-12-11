//! 1. Linker scripts for the ESP32-P4 rev < v3 memory map (see ld/memory_p4v1.x).
//! 2. The PIE (SIMD) kernels in asm/*.S: rustc's LLVM cannot assemble the Espressif
//!    `xespv` instructions, so they are assembled with Espressif's GCC (the one ESP-IDF installs)
//!    and linked as a static library.
//!
//! The assembler is looked up, in order: `$ESP_GCC` (full path of riscv32-esp-elf-gcc), the
//! `PATH`, then the toolchain that the ESP-IDF build of ../with-esp-idf installed in its .embuild.

use std::{
    env,
    path::{Path, PathBuf},
    process::Command,
};

fn main() {
    let manifest = PathBuf::from(env::var("CARGO_MANIFEST_DIR").unwrap());
    let out = PathBuf::from(env::var("OUT_DIR").unwrap());

    println!("cargo:rustc-link-search={}", manifest.join("ld").display());
    println!("cargo:rerun-if-changed=ld");

    assemble_pie(&manifest, &out);
}

fn assemble_pie(manifest: &Path, out: &Path) {
    println!("cargo:rerun-if-env-changed=ESP_GCC");

    let gcc = find_gcc(manifest).unwrap_or_else(|| {
        panic!(
            "riscv32-esp-elf-gcc not found: set ESP_GCC to its path, put it in PATH, or build \
             ../with-esp-idf once (its ESP-IDF install provides it)"
        )
    });
    let tool = |name: &str| gcc.with_file_name(format!("riscv32-esp-elf-{name}"));
    let lib = out.join("libring_pie.a");
    let _ = std::fs::remove_file(&lib);

    for name in ["ring_pie", "pie_spike", "edges_pie", "cells_pie", "radial_pie"] {
        let src = manifest.join(format!("asm/{name}.S"));
        println!("cargo:rerun-if-changed={}", src.display());
        let obj = out.join(format!("{name}.o"));
        // Same ISA as ESP-IDF uses for the P4 rev < v3 (no Zcmp etc.), plus the PIE extensions.
        run(Command::new(&gcc)
            .args(["-march=rv32imafc_zicsr_zifencei_xesploop_xespv2p1", "-mabi=ilp32f", "-c"])
            .arg(&src)
            .arg("-o")
            .arg(&obj));
        // rust-lld rejects the Espressif extensions recorded in the RISC-V attributes section.
        run(Command::new(tool("objcopy")).args(["--remove-section=.riscv.attributes"]).arg(&obj));
        run(Command::new(tool("ar")).arg("crs").arg(&lib).arg(&obj));
    }

    println!("cargo:rustc-link-search=native={}", out.display());
    println!("cargo:rustc-link-lib=static=ring_pie");
}

fn find_gcc(manifest: &Path) -> Option<PathBuf> {
    if let Some(p) = env::var_os("ESP_GCC") {
        return Some(PathBuf::from(p));
    }
    let name = "riscv32-esp-elf-gcc";
    if let Some(path) = env::var_os("PATH") {
        for dir in env::split_paths(&path) {
            if dir.join(name).is_file() {
                return Some(dir.join(name));
            }
        }
    }
    let tools = manifest.join("../with-esp-idf/.embuild/espressif/tools/riscv32-esp-elf");
    let mut versions: Vec<_> = std::fs::read_dir(tools).ok()?.flatten().map(|e| e.path()).collect();
    versions.sort();
    versions
        .into_iter()
        .rev()
        .map(|v| v.join("riscv32-esp-elf/bin").join(name))
        .find(|p| p.is_file())
}

fn run(cmd: &mut Command) {
    let status = cmd.status().unwrap_or_else(|e| panic!("cannot run {cmd:?}: {e}"));
    assert!(status.success(), "{cmd:?} failed: {status}");
}
